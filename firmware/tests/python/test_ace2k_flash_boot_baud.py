"""ace2k_flash and the bootloader's baud: 230400 first, then 1000000, or only --boot-baud.

Some units run their bootloader at 1000000 baud.  Their factory firmware and ace2k keep their
own bauds.  A recovery that answers is the same recovery at either baud: the image is written at
the baud it answered at, and the factory firmware that starts after it is asked at 230400.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import pytest
from flash_sim import ace2k_image, args, factory_image, fl, setup

if TYPE_CHECKING:
    from pathlib import Path
    from types import SimpleNamespace

    from flash_sim import SimHost, SimUnit

FAST = 1_000_000


def run(host: SimHost, a: SimpleNamespace) -> int:
    return fl.Flasher(a, host.deps()).run()


def record_bauds(host: SimHost) -> list[int]:
    """Record the baud of every port the flasher opens, in order."""
    bauds: list[int] = []
    real = host.open_link

    def opened(port: str, baud: int = fl.BAUD) -> SimUnit:
        bauds.append(baud)
        return real(port, baud)

    host.open_link = opened  # type: ignore[method-assign]
    return bauds


def free_port(host: SimHost) -> None:
    """Klipper does not run, so nothing holds the unit's port."""
    host.running = False
    host._sync_proc()


def test_the_restore_finds_recovery_at_1000000(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    unit.boot_baud = FAST
    bauds = record_bauds(host)
    assert run(host, args(image, tmp_path)) == fl.EXIT_OK
    assert unit.ace2k_version == "0.12.0"
    assert "The bootloader answers at 1000000 baud, not 230400." in host.lines
    assert "Recovery answers (boot V1.0.2)." in host.lines
    assert bauds[:2] == [fl.BAUD, FAST]


def test_recovery_at_230400_is_not_probed_at_1000000(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    bauds = record_bauds(host)
    assert run(host, args(image, tmp_path)) == fl.EXIT_OK
    assert FAST not in bauds
    assert not any("1000000" in line for line in host.lines)


def test_a_unit_left_in_recovery_at_1000000_is_found_on_a_free_port(tmp_path: Path) -> None:
    clock, unit, host, image = setup(
        tmp_path, state="recovery", configured=False, image=factory_image()
    )
    unit.boot_baud = FAST
    free_port(host)
    bauds = record_bauds(host)
    a = args(image, tmp_path, port=host.port, version="1.1.31", yes=True)
    assert run(host, a) == fl.EXIT_OK
    assert unit.state == "factory" and unit.version == "V1.1.31"
    assert "The bootloader answers at 1000000 baud, not 230400." in host.lines
    # written at 1000000, then the factory firmware is asked at its own 230400
    assert bauds == [fl.BAUD, FAST, fl.BAUD]
    assert "The factory firmware answers: V1.1.31." in host.lines


def test_the_factory_firmware_is_identified_at_230400_whatever_boot_baud(
    tmp_path: Path,
) -> None:
    clock, unit, host, image = setup(
        tmp_path, state="factory", configured=False, image=ace2k_image("0.12.0")
    )
    unit.boot_baud = FAST
    free_port(host)
    bauds = record_bauds(host)
    host.answers = ["n"]
    a = args(image, tmp_path, port=host.port, boot_baud=FAST)
    assert run(host, a) == fl.EXIT_UNCHANGED
    assert "Unit on" in host.text() and "factory firmware V1.1.31" in host.text()
    assert bauds == [fl.BAUD]


def test_boot_baud_is_the_only_baud_recovery_is_looked_for_at(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    unit.boot_baud = FAST
    bauds = record_bauds(host)
    assert run(host, args(image, tmp_path, boot_baud=FAST)) == fl.EXIT_OK
    assert unit.ace2k_version == "0.12.0"
    # after the reset: 230400 for the factory firmware only, then the given baud
    assert bauds[:2] == [fl.BAUD, FAST]
    assert "The bootloader answers at 1000000 baud, not 230400." in host.lines


def test_boot_baud_refuses_recovery_at_another_baud(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    bauds = record_bauds(host)  # the unit's bootloader runs at 230400
    assert run(host, args(image, tmp_path, boot_baud=FAST)) == fl.EXIT_FAILED
    assert (
        f"The bootloader's recovery answers on {host.port} at 230400 baud, not at the "
        "--boot-baud 1000000 given: run the tool again without --boot-baud." in host.text()
    )
    assert bauds == [fl.BAUD]  # refused at the first answer, before 1000000 is tried
    assert fl.CMD_IAP_UPGRADE not in unit.received


def test_boot_baud_on_a_free_port_in_recovery_changes_nothing(tmp_path: Path) -> None:
    clock, unit, host, image = setup(
        tmp_path, state="recovery", configured=False, image=ace2k_image("0.12.0")
    )
    free_port(host)
    a = args(image, tmp_path, port=host.port, boot_baud=FAST, yes=True)
    assert run(host, a) == fl.EXIT_UNCHANGED
    assert "not at the --boot-baud 1000000 given" in host.text()
    assert "nothing changed" in host.text()
    assert fl.CMD_IAP_UPGRADE not in unit.received


def test_the_restore_that_missed_the_unit_names_the_factory_firmware_with_boot_baud(
    tmp_path: Path,
) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))

    def reset_elsewhere() -> None:
        unit.state = "factory"

    host._reset_unit = reset_elsewhere
    assert run(host, args(image, tmp_path, boot_baud=FAST)) == fl.EXIT_FAILED
    assert "found the factory firmware" in host.text()


def test_a_failed_reopen_after_the_write_says_the_image_was_written(tmp_path: Path) -> None:
    clock, unit, host, image = setup(
        tmp_path, state="recovery", configured=False, image=factory_image()
    )
    unit.boot_baud = FAST
    free_port(host)
    real = host.open_link

    def opened(port: str, baud: int = fl.BAUD) -> SimUnit:
        if unit.received.count(fl.CMD_IAP_FINISH):
            raise fl.RefusedError(f"{port} cannot be opened: gone")
        return real(port, baud)

    host.open_link = opened  # type: ignore[method-assign]
    a = args(image, tmp_path, port=host.port, version="1.1.31", yes=True)
    assert run(host, a) == fl.EXIT_FAILED
    assert "The image was written, but checking it was cut short" in host.text()


def test_identify_refuses_boot_baud() -> None:
    with pytest.raises(SystemExit) as e:
        fl.main(["--identify", "--port", "/dev/null", "--boot-baud", "1000000"])
    assert e.value.code == fl.EXIT_UNCHANGED


def test_nothing_at_either_baud_names_both(tmp_path: Path) -> None:
    clock, unit, host, image = setup(tmp_path, image=ace2k_image("0.12.0"))
    unit.boot_baud = 500_000  # neither of the two the flasher knows
    assert run(host, args(image, tmp_path)) == fl.EXIT_FAILED
    assert "at 230400 or 1000000 baud" in host.text()
    assert "--boot-baud" in host.text()


@pytest.mark.parametrize("value", ["0", "-1", "fast"])
def test_boot_baud_must_be_a_positive_number(value: str) -> None:
    with pytest.raises(SystemExit) as e:
        fl.main(["image.bin", "--boot-baud", value])
    assert e.value.code == fl.EXIT_UNCHANGED
