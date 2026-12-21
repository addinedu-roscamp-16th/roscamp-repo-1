"""Linux process leases and read-only discovery before starting real controllers."""
import errno
import socket
import time

TOPICS = {'central_control': ('/frybot/state',),
          'task_manager': ('/fms/state', '/fms/heartbeat')}


def lease(domain, role):
    """Keep the returned socket alive until exit. No stale PID file after a crash."""
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        sock.bind(f'\0frybot.control.{int(domain)}.{role}')
    except OSError as exc:
        sock.close()
        if exc.errno != errno.EADDRINUSE:
            raise
        raise RuntimeError(f'ROS {domain}: {role} already running locally') from exc
    return sock


def check_graph(node, roles):
    names = node.get_node_names()
    for role in roles:
        if role in names or any(node.count_publishers(t) for t in TOPICS[role]):
            raise RuntimeError(f'{role} already visible on ROS graph; refusing duplicate start')


def preflight(domain, roles=tuple(TOPICS)):
    """Detect older and remote controllers. Never publish commands or stop peers."""
    import rclpy
    from rclpy.context import Context

    ctx = Context()
    ctx.init(args=[], domain_id=int(domain), initialize_logging=False)
    try:
        probe = rclpy.create_node('frybot_start_check', context=ctx,
                                  enable_rosout=False, start_parameter_services=False)
        try:
            until = time.monotonic() + 3.0
            while True:
                check_graph(probe, roles)
                if time.monotonic() >= until:
                    break
                time.sleep(0.1)
        finally:
            probe.destroy_node()
    finally:
        ctx.try_shutdown()


def node_lease(domain, role):
    if domain != 73:
        return None
    guard = lease(domain, role)
    try:
        preflight(domain, (role,))
    except BaseException:
        guard.close()
        raise
    return guard
