from types import SimpleNamespace

import pytest

from mavcore.mav_receiver import Receiver
from mavcore.mavtypes import MAVParamType
from mavcore.protocols import (
    ParamReadProtocol,
    ParamRequestListProtocol,
    ParamSetProtocol,
)


def run_with_replies(protocol, *replies):
    receiver = Receiver()

    def send_msg(request):
        listener = receiver.listeners["PARAM_VALUE"][0]
        for reply in replies:
            listener.process_message(reply)

    sender = SimpleNamespace(
        connection=SimpleNamespace(portdead=False), send_msg=send_msg
    )
    protocol.run(sender, receiver)
    protocol._thread.join(timeout=1)
    assert protocol.finished
    assert not receiver.listeners["PARAM_VALUE"]


def value(name, number, index=0, count=1, system=1, component=1):
    return SimpleNamespace(
        param_id=name,
        param_value=number,
        param_type=MAVParamType.REAL32,
        param_index=index,
        param_count=count,
        get_srcSystem=lambda: system,
        get_srcComponent=lambda: component,
    )


@pytest.mark.parametrize("name", [b"GAIN\x00", "GAIN", "GAIN\x00"])
def test_read_matches_name_and_source(name):
    read = ParamReadProtocol("GAIN")
    run_with_replies(
        read,
        value("OTHER", 1),
        value("GAIN", 2, system=2),
        value("GAIN", 3, component=2),
        value(name, 4),
    )
    assert read.param.value == 4


def test_write_waits_for_echo():
    write = ParamSetProtocol("GAIN", 5, MAVParamType.REAL32)
    run_with_replies(write, value("GAIN", 4), value("GAIN", 5))
    assert write.param.value == 5


def test_list_counts_each_index_once():
    download = ParamRequestListProtocol()
    run_with_replies(
        download,
        value("A", 1, 0, 2),
        value("A", 1, 0, 2),
        value("STAT_BOOTCNT", 7, 65535, 2),
        value("B", 2, 1, 2),
    )
    assert [param.name for param in download.params] == ["A", "B"]
