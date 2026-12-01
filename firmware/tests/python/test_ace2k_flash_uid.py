"""ace2k_flash checks the unit's device id: before the write, against the unit that was asked,
and after it, against the unit that was written.

The id of the unit asked comes from what ran before the reset: Klipper's status of the unit, or
ace2k itself over the cable.  When nothing gave it (the unit was already in recovery, or the host
module does not report it), the id read before the write is the one checked after it.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from flash_sim import UID_KEY, ace2k_image, args, factory_image, fl, setup

if TYPE_CHECKING:
    from pathlib import Path
    from types import SimpleNamespace

    from flash_sim import SimHost, SimUnit

OTHER = (0xAAAA0001, 0xBBBB0002, 0xCCCC0003)
OTHER_KEY = "0100aaaa0200bbbb0300cccc"


def run(host: SimHost, a: SimpleNamespace) -> int:
    return fl.Flasher(a, host.deps()).run()


def free_port(host: SimHost) -> None:
    host.running = False
    host._sync_proc()


def another_unit_after_reset(host: SimHost, unit: SimUnit) -> None:
    """The reset leaves another unit in recovery on the port (one left there by an earlier run)."""
    real = host._reset_unit

    def reset() -> None:
        real()
        unit.uid = OTHER

    host._reset_unit = reset  # type: ignore[method-assign]


def another_unit_after_commit(unit: SimUnit) -> None:
    """Another unit answers on the port once the written image starts."""
    real = unit._schedule_commit

    def commit(linger: bool = False) -> None:
        real(linger)
        unit.uid = OTHER

    unit._schedule_commit = commit  # type: ignore[method-assign]


def test_uid_key_is_the_bytes_in_the_part_order() -> None:
    assert fl.uid_key("112233445566778899AABBCC") == UID_KEY


def test_the_restore_checks_the_unit_asked(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    assert run(host, args(image, tmp_path)) == fl.EXIT_OK
    assert f"Unit id {UID_KEY}: the unit asked." in host.lines


def test_another_unit_in_recovery_after_the_restore_is_not_written(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    another_unit_after_reset(host, unit)
    assert run(host, args(image, tmp_path)) == fl.EXIT_FAILED
    text = host.text()
    assert (
        f"The unit on {host.port} is {OTHER_KEY}, not the unit asked ({UID_KEY}): nothing was "
        "written." in text
    )
    assert "had already reset the unit into the bootloader's recovery" in text
    assert fl.CMD_IAP_UPGRADE not in unit.received


def test_over_the_cable_the_id_comes_from_ace2k(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, configured=False, image=ace2k_image("0.12.0"))
    free_port(host)
    a = args(image, tmp_path, port=host.port, yes=True)
    real_write = unit.write

    def write(data: bytes) -> None:
        real_write(data)
        if unit.state == "recovery":
            unit.uid = OTHER  # the unit reset, and another one answers in recovery

    unit.write = write  # type: ignore[method-assign]
    assert run(host, a) == fl.EXIT_FAILED
    assert f"is {OTHER_KEY}, not the unit asked ({UID_KEY})" in host.text()
    assert fl.CMD_IAP_UPGRADE not in unit.received


def test_without_the_id_from_klipper_the_write_goes_on(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    host.reports_uid = False  # a host module that does not report it
    assert run(host, args(image, tmp_path)) == fl.EXIT_OK
    assert f"Unit id {UID_KEY}." in host.lines


def test_another_unit_after_the_write_is_a_failure(tmp_path: Path) -> None:
    clock, unit, host, image = setup(
        tmp_path, state="factory", configured=False, image=ace2k_image("0.12.0")
    )
    free_port(host)
    another_unit_after_commit(unit)
    a = args(image, tmp_path, port=host.port, yes=True)
    assert run(host, a) == fl.EXIT_FAILED
    assert (
        f"After the write, the unit on {host.port} answers as {OTHER_KEY}, not {UID_KEY}"
        in host.text()
    )


def test_another_unit_after_a_factory_write_is_a_failure(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=factory_image())
    another_unit_after_commit(unit)
    assert run(host, args(image, tmp_path, version="1.1.31")) == fl.EXIT_FAILED
    assert (
        f"After the write, the unit on {host.port} answers as {OTHER_KEY}, not {UID_KEY}"
        in host.text()
    )


def test_a_lost_discover_reply_before_the_write_is_asked_again(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    real = unit._discover
    lost = [False]

    def discover(addr: int, f: fl.Frame) -> bytes | None:
        # count_units has seen the unit; the next DISCOVER, the id's, loses its first reply
        if "Recovery answers (boot V1.0.2)." in host.lines and not lost[0]:
            lost[0] = True
            return None
        return real(addr, f)

    unit._discover = discover  # type: ignore[method-assign]
    assert run(host, args(image, tmp_path)) == fl.EXIT_OK
    assert lost[0]
    assert f"Unit id {UID_KEY}: the unit asked." in host.lines


def test_no_id_before_the_write_says_the_unit_is_in_recovery(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    real = unit._discover

    def discover(addr: int, f: fl.Frame) -> bytes | None:
        if (
            "Recovery answers (boot V1.0.2)." in host.lines
            and unit.received.count(fl.CMD_DISCOVER) > fl.wire.DISCOVER_ROUNDS
        ):
            return None
        return real(addr, f)

    unit._discover = discover  # type: ignore[method-assign]
    assert run(host, args(image, tmp_path)) == fl.EXIT_FAILED
    text = host.text()
    assert f"The unit's id could not be read on {host.port}" in text
    assert "had already reset the unit into the bootloader's recovery" in text
    assert fl.CMD_IAP_UPGRADE not in unit.received


def test_an_image_without_the_id_call_is_not_checked_after_the_write(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    real = unit._schedule_commit

    def commit(linger: bool = False) -> None:
        real(linger)
        unit.has_uid = False  # the written image has no ace2k_uid_query

    unit._schedule_commit = commit  # type: ignore[method-assign]
    assert run(host, args(image, tmp_path)) == fl.EXIT_OK
    assert (
        "Warning: the new firmware did not give its id: the unit written is not checked."
        in host.lines
    )


def test_an_id_of_another_length_is_not_checked_after_the_write(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    real = unit._schedule_commit

    def commit(linger: bool = False) -> None:
        real(linger)
        unit.uid_answer = b"\x01\x02\x03\x04\x05"  # cut short

    unit._schedule_commit = commit  # type: ignore[method-assign]
    assert run(host, args(image, tmp_path)) == fl.EXIT_OK
    assert "the unit written is not checked" in host.text()
