"""Share the FR5's single feedback stream locally. No command forwarding."""
from contextlib import contextmanager
import os
import socket
import struct


def address(ip):
    return f"\0fr5-feedback-{os.getuid()}-{ip}"


def same_user(sock):
    _, uid, _ = struct.unpack("3i", sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    return uid == os.getuid()


@contextmanager
def feedback_socket(ip):
    with socket.socket(socket.AF_UNIX) as local:
        local.settimeout(0.35)
        try:
            local.connect(address(ip))
        except ConnectionRefusedError:
            with socket.create_connection((ip, 20004), timeout=0.35) as direct:
                yield direct
        else:
            if not same_user(local):
                raise PermissionError("状态转发进程用户不匹配")
            yield local


@contextmanager
def relay(ip):
    with socket.socket(socket.AF_UNIX) as listener:
        listener.bind(address(ip))
        listener.listen(1)
        listener.setblocking(False)
        peer = None

        def send(packet):
            nonlocal peer
            if peer is None:
                try:
                    peer, _ = listener.accept()
                except BlockingIOError:
                    return
                if not same_user(peer):
                    peer.close()
                    peer = None
                    return
                peer.setblocking(False)
            try:
                if peer.send(packet) == len(packet):
                    return
            except OSError:
                pass
            # A slow reader must reconnect and preflight against fresh frames.
            peer.close()
            peer = None

        try:
            yield send
        finally:
            if peer is not None:
                peer.close()
