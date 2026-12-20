import argparse

from behavior_adapter import RobotServer, write_manifest

from .audio import AudioProvider
from .provider import ROBOT, Provider


class NavigationServer(RobotServer):
    # Allow immediate restarts after local TCP connections enter TIME_WAIT.
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser(description="TurtleBot3 navigation service")
    commands = parser.add_subparsers(dest="command", required=True)
    check = commands.add_parser("check")
    serve = commands.add_parser("serve")
    for command in (check, serve):
        command.add_argument("profile", choices=[f"{ROBOT}/navigation", f"{ROBOT}/companion"])
    check.add_argument("--output")
    serve.add_argument("--port", type=int, default=8764)
    serve.add_argument("--map-port", type=int, default=8766)
    args = parser.parse_args()
    config = args.profile.split("/")[1]
    provider = Provider()
    providers = [provider]
    if config == "companion":
        providers.append(AudioProvider())
    if args.command == "check":
        write_manifest(args.output, ROBOT, config, providers)
        return

    from .ros import navigation
    from .viewer import viewer

    with navigation() as node:
        provider.navigator = node
        with viewer(node, provider, args.map_port) as url:
            provider.viewer = url
            with NavigationServer(ROBOT, providers, port=args.port, config=config) as server:
                print(f"READY {args.profile} | adapter {args.port} | map {url}", flush=True)
                try:
                    server.serve_forever()
                except KeyboardInterrupt:
                    pass


if __name__ == "__main__":
    main()
