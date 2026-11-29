"""Bounded byte-stream forwarding for the isolated interactive web preview."""
import select
import socket
import threading


class StreamRelay:
    def __init__(self, listener, connect_target, *, max_clients=16):
        self.listener = listener
        self.connect_target = connect_target
        self.stop = threading.Event()
        self.slots = threading.BoundedSemaphore(max_clients)
        self.lock = threading.Lock()
        self.sockets = set()
        self.thread = threading.Thread(target=self._accept, daemon=True)

    def start(self):
        self.listener.settimeout(.25)
        self.thread.start()

    def _accept(self):
        while not self.stop.is_set():
            try:
                client, _ = self.listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            if not self.slots.acquire(blocking=False):
                client.close()
                continue
            threading.Thread(target=self._transfer, args=(client,), daemon=True).start()

    def _transfer(self, client):
        target = None
        try:
            target = self.connect_target()
            client.settimeout(3)
            target.settimeout(3)
            with self.lock:
                self.sockets.update((client, target))
            while not self.stop.is_set():
                ready, _, _ = select.select((client, target), (), (), .25)
                for source in ready:
                    data = source.recv(65536)
                    if not data:
                        return
                    (target if source is client else client).sendall(data)
        except (OSError, ValueError):
            pass
        finally:
            with self.lock:
                self.sockets.discard(client)
                if target is not None:
                    self.sockets.discard(target)
            for sock in (client, target):
                if sock is not None:
                    try:
                        sock.shutdown(socket.SHUT_RDWR)
                    except OSError:
                        pass
                    sock.close()
            self.slots.release()

    def close(self):
        self.stop.set()
        self.listener.close()
        with self.lock:
            sockets = tuple(self.sockets)
        for sock in sockets:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        if self.thread.is_alive():
            self.thread.join(timeout=2)
