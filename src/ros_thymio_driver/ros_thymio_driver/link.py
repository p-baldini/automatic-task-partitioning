"""Serial link to a Thymio (USB cable or wireless dongle), through thymiodirect: no Thymio Suite is needed."""
import asyncio

from typing import Callable

from serial import Serial
from thymiodirect import Thymio

# Aseba assembly running prox.comm.enable(1) (native functions take the addresses of their arguments)
ENABLE_COMM = """
    dc end_toc
    dc _ev.init, init
end_toc:
init:
    push 1
    store _userdata
    push _userdata
    callnat _nf.prox.comm.enable
    stop
"""

# The only variables read: thymiodirect refreshes just these in the background
READ_VARIABLES = {"prox.horizontal", "prox.ground.delta", "prox.comm.rx._payloads", "prox.comm.rx._intensities"}


class ThymioLink:
    """
    The first Thymio on a serial port, with its infrared communication enabled. Reads return the last values refreshed
    in the background (every `refreshing_rate` s); writes are sent at once. Errors reach `on_error`, from another thread.
    """

    def __init__(self, port: str, refreshing_rate: float, on_error: Callable[[Exception], None]) -> None:
        Serial(port).close()  # fail fast: thymiodirect would wait forever on a port it cannot open
        self.thymio = Thymio(serial_port=port, refreshing_rate=refreshing_rate, refreshing_coverage=READ_VARIABLES,
                             on_comm_error=on_error, loop=asyncio.new_event_loop())
        self.thymio.connect()  # blocks until the robot answers
        node_id = self.thymio.first_node()
        self.thymio.run_asm(node_id, ENABLE_COMM)  # loading a program resets the robot: do it before any write
        self.node = self.thymio[node_id]

    def __getitem__(self, name: str):
        return self.node[name]

    def __setitem__(self, name: str, value) -> None:
        self.node[name] = value

    def close(self) -> None:
        """Close the port and stop the background thread."""
        proxy = self.thymio.thymio_proxy
        proxy.connection.shutdown()
        proxy.loop.call_soon_threadsafe(proxy.loop.stop)
        self.thymio.thread.join()
