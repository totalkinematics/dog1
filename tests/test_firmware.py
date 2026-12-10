"""Spec acceptance check 4 (firmware compiles with 0 warnings, flash under 60%) and
the firmware's own C++ logic, compiled for the host (D26)."""

import os
import re
import shutil
import subprocess

import numpy as np
import pytest

from conftest import ROOT, run, tail
from cad import parameters as P
from sim import firmware_lib as fw

PIO = shutil.which("pio")


@pytest.mark.skipif(PIO is None, reason="PlatformIO not installed (uv tool install platformio)")
def test_check4_firmware_compiles_clean(tmp_path):
    build = tmp_path / "build"
    env = dict(os.environ, PLATFORMIO_BUILD_DIR=str(build))
    r = run([PIO, "run", "-d", "firmware"], timeout=1200, env=env)
    out = r.stdout + r.stderr
    assert r.returncode == 0, tail(r)
    assert build.exists(), "PlatformIO did not use the fresh build folder"
    assert "Compiling" in out, "nothing was compiled"
    warnings = [ln for ln in out.splitlines() if "warning:" in ln]
    assert not warnings, "\n".join(warnings[:20])
    m = re.search(r"FLASH: code:(\d+), data:(\d+), headers:(\d+)\s+free for files:(\d+)", out)
    assert m, tail(r)
    code, data, headers, free = map(int, m.groups())
    used = code + data + headers
    assert used / (used + free) < 0.60, f"flash {used} of {used + free} bytes"


def test_joint_limits_match_python():
    qs = np.arange(-62.13, 62.2, 2.5)
    for leg, end in ((0, "front"), (1, "front"), (2, "rear"), (3, "rear")):
        for a in qs:
            for b in qs:
                assert P.joint_pose_allowed(a, b, end) == fw.allowed(leg, np.radians([0.0, a, b])), (leg, a, b)
    assert fw.allowed(0, np.radians([29.0, 0, 0])) and not fw.allowed(0, np.radians([31.0, 0, 0]))
    assert not fw.allowed(0, [float("nan"), 0.0, 0.0])


def test_kinematics_round_trip():
    rng = np.random.default_rng(3)
    done = 0
    while done < 1000:
        leg = int(rng.integers(4))
        q = np.radians(rng.uniform([-30, -60, -60], [30, 60, 60]))
        if not fw.allowed(leg, q):
            continue
        q2 = fw.ik(leg, fw.fk(leg, q))
        assert q2 is not None and np.abs(q2 - q).max() < 1e-3, (leg, q, q2)
        done += 1


def test_gait_trots_inside_the_limits():
    g = fw.Gait()
    zs = []
    for _ in range(3000):
        feet = g.step(0.001, 400.0, 0.0, 0.0, True)
        zs.append(feet[:, 2])
        for leg in range(4):
            q = fw.ik(leg, feet[leg])
            assert q is not None and fw.allowed(leg, q)
    assert abs(np.ptp(np.array(zs)) - P.GAIT_STEP_HEIGHT) < 0.5
    for _ in range(3000):
        g.step(0.001, 0.0, 0.0, 0.0, False)
    assert not g.moving


def test_a_reset_teensy_does_not_arm_on_an_app_that_was_armed():
    """Neon re-check 2026-12-02, dog1-code-4 F3. The supervisor started with enable off, so the first enabled
    command after a reset was an edge and armed it. An app armed before a USB lead came out, or a Teensy reset
    behind a UART that never reports it, keeps sending enable on: the reset Teensy walked off with no operator
    action. Now a reset Teensy arms only after it has seen enable off."""
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    for t in range(0, 500, 50):
        for n in range(1, 13):
            s.heartbeat(n, t, 0)
            s.encoder(n, t)
        s.command(t, True)
        assert s.update(t) == 0, t
    s.command(500, False)
    assert s.update(500) == 0
    s.command(510, True)
    assert s.update(510) == 1


def test_supervisor_watchdog_rearm_and_faults():
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))

    def healthy(t, err_node=None):
        for n in range(1, 13):
            s.heartbeat(n, t, 1 if n == err_node else 0)
            s.encoder(n, t)

    healthy(0)
    s.command(0, False)
    assert s.update(0) == 0
    s.command(10, True)
    healthy(10)
    assert s.update(10) == 1          # enable edge with healthy drivers: active
    healthy(300)
    assert s.update(300) == 1         # 290 ms since the last command
    healthy(320)
    assert s.update(320) == 2         # 310 ms: holding
    s.command(330, True)
    healthy(330)
    assert s.update(330) == 2         # enable without a new edge does not restart
    s.command(340, False)
    assert s.update(340) == 0
    s.command(350, True)
    assert s.update(350) == 1         # re-armed
    assert s.update(560) == 3         # drivers silent for 230 ms: fault
    assert s.fault() == 1 and s.fault_node() == 1
    s.clear_fault(560)
    assert s.update(560) == 3         # cannot clear while still silent
    healthy(570)
    s.clear_fault(570)
    assert s.update(570) == 0
    s.command(580, False)
    s.command(590, True)
    healthy(590)
    assert s.update(590) == 1
    healthy(600, err_node=5)
    assert s.update(600) == 3 and s.fault() == 2 and s.fault_node() == 5


ODRIVE_CPP = r"""
#include <cstdio>
#include "odrive_can.h"
using namespace dog1::odrive;
int main() {
  const Frame e = requestEncoder(7), q = requestIq(7);
  std::printf("%x %d %d %x %d %d\n", e.id, e.rtr, e.len, q.id, q.rtr, q.len);
  return 0;
}
"""


def test_feedback_is_requested(tmp_path):
    """ODrive 0.5.1 sends only its heartbeat unasked and answers encoder estimates and Get_Iq
    only to a remote frame (D37), so the firmware must ask for every reading it waits for."""
    src, exe = tmp_path / "x.cpp", tmp_path / "x"
    src.write_text(ODRIVE_CPP)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    f"-I{ROOT / 'firmware' / 'include'}", str(src), str(ROOT / "firmware" / "src" / "odrive_can.cpp"),
                    "-o", str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split()
    assert out == ["e9", "1", "8", "f4", "1", "8"]
    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    assert "return od::requestEncoder(node);" in main and "return od::requestIq(node);" in main  # through the pacer


def test_supervisor_clears_the_estop_it_caused():
    """Fault e-stops every driver, and ODrive 0.5.1 latches ESTOP_REQUESTED in each one's error
    word until a Clear_Errors frame (D38). Clear fault must work while the drivers still report
    it; arming must not, and a refused arm must say why."""
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    estop = 0x4000

    def drivers(t, err=0, silent=()):
        for n in range(1, 13):
            if n not in silent:
                s.heartbeat(n, t, err)
                s.encoder(n, t)

    drivers(0)
    s.command(0, False)
    s.command(10, True)
    drivers(10)
    assert s.update(10) == 1
    drivers(20, err=1)
    assert s.update(20) == 3          # a driver error: fault, and the firmware e-stops all
    drivers(250, err=estop, silent=(4,))
    s.command(250, False)
    s.clear_fault(250)
    assert s.update(250) == 3         # node 4 silent for 230 ms: no clear
    drivers(260, err=estop)
    s.clear_fault(260)
    assert s.update(260) == 0         # all answering: idle, though each still reports the e-stop
    drivers(300, err=estop)           # this heartbeat left before the firmware's Clear_Errors
    s.command(310, True)
    assert s.update(310) == 3 and s.fault() == 2 and s.fault_node() == 1   # refused arm: fault, with the node
    drivers(400)
    s.clear_fault(400)
    assert s.update(400) == 0         # the clear is done in update() (Neon review 2026-12-02, C26)
    s.command(410, False)
    s.command(420, True)
    drivers(420)
    assert s.update(420) == 1         # error-free: armed


def test_clear_then_arm_waits_for_the_drivers_word_after_the_clear():
    """Neon review 2026-12-02 C26: a clear and an enable edge read in the same pass of loop() jumped Fault ->
    Active in one update(), past the Clear_Errors, the idle request and the capture the firmware does on the way;
    and the clear wiped every error word, so an arm right after it went ahead before any driver had reported
    since. Now update() does the clear, so Idle lasts at least a tick and an edge read before it is dropped,
    and arming waits for each driver's first heartbeat after the clear and is judged on what it carries."""
    estop = 0x4000

    def drivers(s, t, err=0):
        for n in range(1, 13):
            s.heartbeat(n, t, err)
            s.encoder(n, t)

    def faulted_and_cleared(clear_tick=True):
        s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
        drivers(s, 0)
        s.command(0, False)
        s.command(10, True)
        assert s.update(10) == 1
        drivers(s, 20, err=1)
        assert s.update(20) == 3
        drivers(s, 30, err=estop)
        s.command(40, False)
        s.clear_fault(40)
        if clear_tick:
            assert s.update(40) == 0
        return s

    # a clear and an enable edge in the same pass: Idle, never straight to Active
    s = faulted_and_cleared(clear_tick=False)
    s.command(41, True)
    assert s.update(41) == 0
    assert s.update(42) == 0          # the edge read before the clear does not arm later either

    # an arm right after the clear waits for every driver's next heartbeat
    s = faulted_and_cleared()
    s.command(45, True)
    for n in range(1, 13):
        s.encoder(n, 45)
    assert s.update(45) == 0
    drivers(s, 90)
    assert s.update(90) == 1

    # and is judged on it: a driver still e-stopped refuses the arm with its node
    s = faulted_and_cleared()
    s.command(45, True)
    drivers(s, 60, err=estop)
    assert s.update(60) == 3 and (s.fault(), s.fault_node()) == (2, 1)

    # a driver that says nothing after the clear refuses it as silent within the feedback timeout
    s = faulted_and_cleared()
    mode = 0
    for t in range(45, 45 + 2 * int(P.DRIVER_FEEDBACK_TIMEOUT_MS), 5):
        for n in range(1, 13):
            s.encoder(n, t)
        s.command(t, True)
        mode = s.update(t)
        if mode != 0:
            break
    assert mode == 3 and s.fault() == 1 and t <= 40 + int(P.DRIVER_FEEDBACK_TIMEOUT_MS), (mode, t)


class FakeDriver:
    """A 0.5.1 driver: at power-up it counts from its encoder's angle within one motor turn (encoder.cpp:494-508)."""

    def __init__(self, motor_turns: float) -> None:
        self.turns_at_start = round(motor_turns)

    def count(self, motor_turns: float) -> float:
        return motor_turns - self.turns_at_start


def _motor(q: float, zero: float, direction: float) -> float:
    return zero + direction * q * P.CAPSTAN_RATIO / (2 * np.pi)


def test_a_command_lands_where_the_reading_came_from():
    """C1 (check 2026-12-02): reading and command convert through one DriverJoint, so arming in the
    power-up pose sends each driver its own count, whatever the zero and the turn the driver started in."""
    step = np.radians(2.0)
    for zero in (0.0, 0.40, -0.45, 3.3, -1.9):
        for direction in (1.0, -1.0):
            for q0 in np.radians([0.0, 10.0, -10.0, 14.0, -14.0]):
                motor = _motor(q0, zero, direction)
                driver = FakeDriver(motor)
                dj = fw.DriverJoint(zero, direction)
                assert dj.reading(driver.count(motor), 0)
                case = (zero, direction, np.degrees(q0))
                assert dj.joint() == pytest.approx(q0, abs=1e-4), case
                assert dj.command(q0) == pytest.approx(driver.count(motor), abs=1e-4), case
                assert dj.command(q0 + step) == pytest.approx(driver.count(_motor(q0 + step, zero, direction)), abs=1e-4), case
                dj.reading(driver.count(motor), 1, 2.0)        # 2 turn/s at the motor
                assert dj.rate() == pytest.approx(direction * 2.0 * 2 * np.pi / P.CAPSTAN_RATIO, rel=1e-5), case


def test_every_entry_to_active_settles():
    """C12 (check 2026-12-02): back from Holding the gait restarts too, so it settles at the arming rate as
    from Idle instead of at the full slew rate."""
    main = (ROOT / "firmware/src/main.cpp").read_text()
    active = re.search(r"case Mode::Active:(.*?)break;", main.split("void onModeChange", 1)[1], re.S).group(1)
    assert "gSettling = true;" in active and "if (from == Mode::Idle)" in active
    assert "gSettling = true;" not in active.split("if (from == Mode::Idle)", 1)[1].split("}", 1)[0]


def test_arming_sends_the_captured_targets_before_closed_loop():
    """Neon review 2026-12-02 C27: a driver entering closed loop must already hold the captured pose as its
    input. Stock 0.5.1 resets input_pos to its own estimate on entry (axis.cpp:319-338); a build that does not
    would run on its last target from before Idle. So the targets go out first and their period restarts there.
    R16/R17: can_hw transmits in strict FIFO order on single mailbox MB9 (with MB8 reserved TX_INACTIVE for
    ERR005829), and closed-loop requests wait for kClosedLoopAfterUs plus gOutCount == 0, drained pacer, and
    canhw::txIdle(). dog1-code-1 F1 / dog1-code-3 F1: a later micros() taken from the pass's earlier one
    wrapped to 4e9 and sent the targets twice; nothing compares the two now."""
    main = (ROOT / "firmware/src/main.cpp").read_text()
    active = re.search(r"case Mode::Active:(.*?)break;", main.split("void onModeChange", 1)[1], re.S).group(1)
    entry = active.split("if (from == Mode::Idle)", 1)[1].split("}", 1)[0]
    order = [entry.find(s) for s in ("captureTargets();", "sendTargets(now_us);", "gClosedLoopPending = true;")]
    assert -1 not in order and order == sorted(order), order
    assert "setAllAxes(od::kClosedLoop)" not in entry
    after = int(re.search(r"kClosedLoopAfterUs = (\d+)u;", main).group(1))
    assert after >= 2 * 12 * 130  # 12 eight-byte frames of at most 130 bits at 1 Mbit/s, twice over
    loop = main.split("void loop()", 1)[1]
    assert "static_cast<int32_t>(micros() - gClosedLoopAtUs) >= 0" in loop and "setAllAxes(od::kClosedLoop);" in loop
    assert "gOutCount == 0 && gPacer.queued(micros()) <= 0.0f" in loop  # every target has left (dog1-code-6 F2)
    assert "if (to == Mode::Idle || to == Mode::Fault) gClosedLoopPending = false;" in main  # Holding keeps it (F4)
    assert "gLastCmdUs" not in main and "gChangeUs" not in main
    send = re.search(r"void sendTargets\(uint32_t now_us\) \{(.*?)\n\}", main, re.S).group(1)
    assert "gPacer.targetsSent(now_us);" in send


def _tx_constants():
    main = (ROOT / "firmware/src/main.cpp").read_text()
    held = int(re.search(r"kTxHeld = (\d+);", main).group(1))
    reserve = int(re.search(r"kTxReserve = (\d+);", main).group(1))
    drain = float(re.search(r"kTxDrainPerMs = ([\d.]+)f;", main).group(1))
    return main, held, reserve, drain


def test_a_mode_change_always_fits_beside_the_periodic_frames():
    """Neon review 2026-12-02 M24 and its re-checks (dog1-code-3 F1, F2; dog1-code-6 F1, F2, F4; R16/R17).
    can_hw uses single strict-FIFO TX mailbox MB9 (with MB8 reserved TX_INACTIVE for ERR005829) fed by a
    63-slot software ring (64 frames total), and TxPacer models a conservative 40-frame budget (kTxHeld = 40).
    Every frame outside the pacer waits in an outbox and goes out only as the pacer's room() allows; the
    periodic frames and the repeats wait for it to empty; entering Fault calls canhw::abortTx(), clears the
    outbox, and calls gPacer.aborted(now_us) so all 12 e-stops fit immediately and nothing stale follows them;
    and the closed-loop requests go only once every target has left the transmit path.

    Here main.cpp's loop is simulated against the pacer's 40-frame budget draining no faster than the pacer
    assumes, with the changes thrown in 50 us and 1 ms apart at every phase of the periodic cycle."""
    main, held, reserve, drain = _tx_constants()
    can_hw_src = (ROOT / "firmware/lib/can_hw/src/can_hw.cpp").read_text()
    assert "TX_SIZE_2" in can_hw_src and "TX_SIZE_32" not in can_hw_src
    assert "bus.write(" not in can_hw_src
    tx_q = int(re.search(r"kTxQueueSize\s*=\s*(\d+)u;", can_hw_src).group(1))
    assert (tx_q - 1) + 1 >= held and held == 40, (tx_q, held)
    # the bus drains more than the pacer assumes: 1 Mbit/s, 130-bit frames, replies and heartbeats take their share
    others = 12 * (P.ENCODER_FEEDBACK_RATE_HZ + P.IQ_POLL_RATE_HZ) * 130 + 12 * 1000 / P.DRIVER_HEARTBEAT_MS * 130
    assert drain <= (1e6 - others) / 130 / 1000
    periods = [round(1e6 / r) for r in (P.CAN_COMMAND_RATE_HZ, P.ENCODER_FEEDBACK_RATE_HZ, P.IQ_POLL_RATE_HZ,
                                         P.VBUS_POLL_RATE_HZ)]
    demand = 12 * (P.CAN_COMMAND_RATE_HZ + P.ENCODER_FEEDBACK_RATE_HZ + P.IQ_POLL_RATE_HZ) / 1000
    assert demand < 0.85 * drain  # the pacer keeps up with room to spare
    after = int(re.search(r"kClosedLoopAfterUs = (\d+)u;", main).group(1))
    size = int(re.search(r"kOutboxSize = (\d+);", main).group(1))

    # (time in the 500 ms cycle, event): the operator's commands and the supervisor's faults as close as one control
    # pass, 50 us, or one millisecond apart, beside the repeats
    cycle = [(0, "fault"), (100_050, "leave"), (101_050, "fault"), (201_000, "leave"), (250_050, "arm"),
             (251_000, "fault"), (300_000, "leave"), (301_000, "arm"), (302_000, "hold"), (350_000, "fault"),
             (350_050, "leave"), (351_050, "fault"), (400_000, "leave"), (450_050, "arm")]
    step_us, total_us = 50, 1_500_000
    superseded_all = 0
    for shift in range(0, 10_000, 750):  # on the 50 us step, at every phase of the 5, 10 and 40 ms cycles
        tx = fw.TxPacer(held, reserve, drain, *periods, 12)
        queue, dropped, mode = 0.0, 0, "idle"
        outbox, written, pending, at, last_rep, superseded = [], [], False, 0, 0, 0
        sent = np.zeros((4, 13), int)
        events = {200_000 + shift + c * 500_000 + t: e for c in range(2) for t, e in cycle}
        for now in range(0, total_us, step_us):
            queue = max(0.0, queue - drain * step_us / 1000)

            def flush():
                nonlocal queue
                k = min(len(outbox), tx.room(now))
                for kind in outbox[:k]:
                    written.append((now, kind))
                del outbox[:k]
                tx.wrote(now, k) if k else None
                queue += k

            def push(kind, n=12):
                outbox.extend([kind] * n)
                assert len(outbox) <= size
                flush()

            e = events.get(now)
            if e == "fault":
                mode, pending = "fault", False
                superseded += sum(k != "estop" for k in outbox)
                queue = min(queue, 1.0)
                outbox.clear()
                tx.aborted(now)
                push("estop")
                assert not outbox, "aborted() must open room for all 12 e-stops immediately"
                last_rep = now
            elif e == "leave" and mode == "fault":
                mode, pending = "idle", False
                push("clear")
                push("idle")
                last_rep = now
            elif e == "arm" and mode == "idle":
                mode, pending, at = "active", True, now + after
                push("target")
                tx.targets_sent(now)
            elif e == "hold" and mode == "active":
                mode = "holding"
            flush()
            if pending and mode in ("active", "holding") and now >= at and not outbox and tx.queued(now) <= 0.0:
                assert queue < 1e-6, "a closed-loop request went beside a target still queued"
                pending = False
                push("closed")
            if not outbox and not pending:
                for kind, node in tx.next(now, mode in ("active", "holding")):
                    sent[kind, node] += 1
                    queue += 1
            if mode == "idle" and not outbox and now - last_rep >= 50_000:
                last_rep = now
                push("idle")
            if mode == "fault" and not outbox and now - last_rep >= 100_000:
                last_rep = now
                push("estop")
            dropped += max(0, int(np.ceil(queue - held - 1e-9)))
            queue = min(queue, held)
        assert dropped == 0, shift
        superseded_all += superseded
        faults = [t for t, e in events.items() if e == "fault"]
        for t in faults:  # nothing queued before a fault goes out after its e-stops
            later = [k for w, k in written if w >= t and w < t + 100_000]
            assert later[:12] == ["estop"] * 12, (shift, t, later[:14])  # the e-stops first, nothing stale before them
        armed = [k for _, k in written].count("closed")
        assert armed == 12 * 4, (shift, armed)  # every arming, the one held at once included, gets closed loop
        seconds = total_us / 1e6
        for kind, rate in ((1, P.ENCODER_FEEDBACK_RATE_HZ), (2, P.IQ_POLL_RATE_HZ)):
            assert sent[kind, 1:].min() >= 0.9 * rate * seconds, (kind, sent[kind, 1:].min())
    assert superseded_all > 0  # at some phases a fault did find a change still waiting, and dropped it

    # a stamp older than the last one drains nothing (dog1-code-3 F1's wrap made a later stamp look 4e9 us old)
    tx = fw.TxPacer(held, reserve, drain, *periods, 12)
    tx.next(1000, True)
    tx.wrote(50_000, 10)
    assert tx.queued(49_000) == pytest.approx(10.0)
    assert tx.queued(51_000) == pytest.approx(10.0 - drain)

    # NEON-R16-3: TxPacer::aborted() resets model to 1 on-wire frame so all 12 e-stops fit immediately
    # even when the path was completely full; also verify first-call and backward-timestamp edge cases.
    full = fw.TxPacer(held, reserve, drain, *periods, 12)
    full.wrote(100_000, held)
    assert full.room(100_000) == 0
    full.aborted(100_000)
    assert full.queued(100_000) == pytest.approx(1.0)
    assert full.room(100_000) == held - 2 - 1 and full.room(100_000) >= 12
    # Backward timestamp on aborted(): resets queued to 1.0 without wrap underflow and preserves model_us_
    full.wrote(150_000, 35)
    full.aborted(149_000)
    assert full.queued(149_500) == pytest.approx(1.0)
    assert full.queued(150_200) == pytest.approx(0.0)
    # First-call edge case (started_ == false): aborted() initializes model_us_ and sets queued = 1.0
    fresh = fw.TxPacer(held, reserve, drain, *periods, 12)
    fresh.aborted(10_000)
    assert fresh.queued(10_000) == pytest.approx(1.0)
    assert fresh.queued(10_200) == pytest.approx(0.0)

    # the firmware sends its periodic frames only through the pacer, and counts every other frame in it
    loop = main.split("void loop()", 1)[1]
    assert "gPacer.next(micros()," in loop
    for poll in ("od::requestEncoder(", "od::requestIq(", "od::requestVbus("):
        assert poll not in loop
    flush = re.search(r"void flushOutbox\(\) \{(.*?)\n\}", main, re.S).group(1)
    assert "gPacer.room(now_us)" in flush and "gPacer.wrote(now_us, 1);" in flush
    fault_case = main.split("case Mode::Fault:", 1)[1].split("break;", 1)[0]
    fault_order = [
        fault_case.find(s)
        for s in ("dog1::canhw::abortTx();", "gOutCount = 0;", "gPacer.aborted(now_us);", "estopAll();")
    ]
    assert -1 not in fault_order and fault_order == sorted(fault_order), fault_case
    assert "gOutCount == 0 && !gClosedLoopPending" in loop
    assert loop.count("gOutCount == 0 && nowMs - gLast") == 2  # the Idle and e-stop repeats wait for the outbox
    room = fw.TxPacer(held, reserve, drain, *periods, 12)
    room.wrote(0, held - 5)
    assert room.room(0) == 5 - 2 and room.room(1000) == 5 - 2 + int(drain)


def test_a_runaway_or_unreadable_joint_counts_as_following_error():
    """Neon review 2026-12-02 M24 (following-error gate). checkMotion skipped every joint at 1 rad/s or more, so a
    joint running away from its target (a reversed motor, a limp leg falling) never counted, and a
    NaN rate or position was skipped too. The rule now lives in one host-tested function: a slow joint counts as
    before; a fast joint counts unless it is moving toward its target (a healthy one lags a fast target); anything
    not finite is NaN, which the supervisor counts as past the limit."""
    import math

    stall = P.FOLLOW_STALL_RAD_S
    assert fw.follow_error(0.5, 0.3, 0.1) == pytest.approx(0.2)          # slow: counts
    assert fw.follow_error(0.5, 0.3, 2 * stall) == 0.0                   # fast toward the target: a lag
    assert fw.follow_error(0.5, 0.3, -2 * stall) == pytest.approx(0.2)   # fast away from it: counts
    assert fw.follow_error(-0.5, -0.3, 2 * stall) == pytest.approx(0.2)
    for args in ((0.5, float("nan"), 0.0), (0.5, 0.3, float("nan")), (float("inf"), 0.3, 0.0)):
        assert math.isnan(fw.follow_error(*args)), args

    # a joint running away at 3 rad/s faults `following` with its node within the hold time past the limit
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    s.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
             int(P.FOLLOW_ERROR_WINDOW_MS))
    for n in range(1, 13):
        s.heartbeat(n, 0)
        s.encoder(n, 0)
    s.command(0, False)  # enable off first: a reset supervisor arms only on an edge it saw
    s.command(0, True)
    s.motion(0, 0.0)
    assert s.update(0) == 1
    mode, t = 1, 0
    for t in range(1, 400):
        if t % 10 == 0:
            for n in range(1, 13):
                s.heartbeat(n, t)
                s.encoder(n, t)
            s.command(t, True)
        q = -3.0 * t / 1000.0                                            # target 0, joint running negative
        s.motion(t, 0.0, fw.follow_error(0.0, q, -3.0), 8)
        mode = s.update(t)
        if mode == 3:
            break
    assert mode == 3 and (s.fault(), s.fault_node()) == (5, 8) and t <= 50 + int(P.FOLLOW_ERROR_MS) + 5, t

    # OPUS-R51-3 (F5): an unreadable joint's NaN following error must count as past the limit
    # in Supervisor::onMotion (safety.cpp:168), faulting Following with its node at FOLLOW_ERROR_MS
    # without recording NaN as follow_peak().
    s_nan = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    s_nan.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD,
                 int(P.FOLLOW_ERROR_MS), int(P.FOLLOW_ERROR_WINDOW_MS))
    for n in range(1, 13):
        s_nan.heartbeat(n, 0)
        s_nan.encoder(n, 0)
    s_nan.command(0, False)
    s_nan.command(0, True)
    s_nan.motion(0, 0.0, 0.0, 0)
    assert s_nan.update(0) == 1
    nan_err = fw.follow_error(0.5, float("nan"), 0.0)
    assert math.isnan(nan_err)
    follow_hold = int(P.FOLLOW_ERROR_MS)
    for t in range(1, follow_hold + 1):
        if t % 10 == 0:
            for n in range(1, 13):
                s_nan.heartbeat(n, t)
                s_nan.encoder(n, t)
            s_nan.command(t, True)
        s_nan.motion(t, 0.0, nan_err, 7)
        mode = s_nan.update(t)
        if t < follow_hold:
            assert mode == 1, f"NaN follow error faulted early at t={t}"
        else:
            assert mode == 3 and (s_nan.fault(), s_nan.fault_node()) == (5, 7), (
                f"OPUS-R51-3: NaN follow error failed to fault at t={t}: mode={mode}, fault={s_nan.fault()}"
            )
    assert s_nan.follow_peak() == 0.0

    main = (ROOT / "firmware/src/main.cpp").read_text()
    check = main.split("void checkMotion", 1)[1].split("\n}", 1)[0]
    assert "countedFollowError(" in check and "FOLLOW_STALL_RAD_S" not in check
    assert "fw.follow_errors(" in (ROOT / "sim/sim_server.py").read_text()


def test_main_converts_only_through_the_driver_joint():
    """C1: one conversion each way; main.cpp may not convert turns and radians on its own."""
    main = (ROOT / "firmware/src/main.cpp").read_text()
    for name in ("jointRad(", "motorTurns(", "turnOffset("):
        assert name not in main, name

WATCHDOG_EXPIRED = 0x800  # AXIS_ERROR_WATCHDOG_TIMER_EXPIRED in 0.5.1 (tools/odrive/enums.py)


def _started_and_moved(direction: float, q: float):
    """The Teensy and one driver started in the power-up pose; then the joint moved to q."""
    driver = FakeDriver(0.0)
    dj = fw.DriverJoint(0.0, direction)
    assert dj.heartbeat(0, 0) and dj.reading(driver.count(0.0), 0)
    for t in range(100, 1100, 100):              # heartbeats every 100 ms, readings between
        assert dj.heartbeat(0, t) and dj.reading(driver.count(_motor(q * t / 1000, 0.0, direction)), t + 5)
    return driver, dj, _motor(q, 0.0, direction), 1005  # its last reading


def test_a_quiet_bus_keeps_the_turn():
    """C2 (check 2026-12-02): the turn is taken once per Teensy start. A driver that ran on through a
    silence deaf to the Teensy has latched its own watchdog error (0.1 s), which only a running driver
    can hold; it keeps its turn. Before, the Teensy re-took the turn and believed -7.5 deg at +30 deg."""
    gap = int(P.DRIVER_FEEDBACK_TIMEOUT_MS) + 100
    for direction in (1.0, -1.0):
        for q in np.radians([30.0, -45.0]):
            driver, dj, motor, t = _started_and_moved(direction, q)
            # in Idle the Teensy clears errors every 100 ms; it must not clear the evidence before the judgement
            assert dj.may_clear(t + 50) and not dj.may_clear(t + int(P.DRIVER_FEEDBACK_TIMEOUT_MS) // 2)
            assert dj.reading(driver.count(motor), t + gap)
            assert not dj.may_clear(t + gap + 1)
            assert dj.heartbeat(WATCHDOG_EXPIRED, t + gap + 20)
            assert dj.may_clear(t + gap + 21)
            assert dj.joint() == pytest.approx(q, abs=1e-4), (direction, np.degrees(q))
            assert dj.command(q) == pytest.approx(driver.count(motor), abs=1e-4)


def test_a_restarted_driver_loses_its_turn():
    """C2: a driver that restarted counts again from its power-up angle and has no error, so after a
    silence a heartbeat without the watchdog error loses the turn: a fault that only a Teensy reset in
    the power-up pose clears. A driver that heard the Teensy all along is judged the same way (safe)."""
    gap = int(P.DRIVER_FEEDBACK_TIMEOUT_MS) + 100
    for q in np.radians([30.0, 10.0, 0.0]):
        driver, dj, motor, t = _started_and_moved(1.0, q)
        restarted = FakeDriver(motor)
        assert dj.reading(restarted.count(motor), t + gap)   # not judged until its heartbeat
        assert not dj.heartbeat(0, t + gap + 20), np.degrees(q)
        assert not dj.reading(restarted.count(motor), t + gap + 25)
    # check 2026-12-02 R1: a driver restarted while its CAN was out latches the watchdog error by itself about
    # 1.6 s after its power returns. It sent no heartbeat for 1.5 s, so the gap loses the turn whatever it carries.
    for q in np.radians([30.0, -45.0, 60.0]):
        driver, dj, motor, t = _started_and_moved(1.0, q)
        restarted = FakeDriver(motor)
        back = t + int(P.DRIVER_RESTART_GAP_MS)
        assert dj.reading(restarted.count(motor), back)
        assert not dj.heartbeat(WATCHDOG_EXPIRED, back + 20), np.degrees(q)
        assert dj.lost() and not dj.reading(restarted.count(motor), back + 25)
    # silences shorter than the timeout, and a driver whose readings stop while its heartbeats go on, are not judged
    driver, dj, motor, t = _started_and_moved(1.0, 0.3)
    assert dj.reading(driver.count(motor), t + int(P.DRIVER_FEEDBACK_TIMEOUT_MS) - 10)
    for t2 in range(t + 300, t + 1000, 100):
        assert dj.heartbeat(0, t2)
    assert dj.reading(driver.count(motor), t + 1000)

    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    for node in range(1, 13):
        s.heartbeat(node, 0)
        s.encoder(node, 0)
    s.command(0, False)  # enable off first: a reset supervisor arms only on an edge it saw
    s.command(0, True)
    assert s.update(0) == 1
    s.turn_lost(5)
    assert s.update(5) == 3 and (s.fault(), s.fault_node()) == (6, 5)
    s.turn_lost(7)
    assert s.fault_node() == 5                      # the first lost driver is the one reported
    for node in range(1, 13):
        s.heartbeat(node, 10)
        s.encoder(node, 10)
    s.clear_fault(10)
    assert s.update(10) == 3                        # clearing is refused: only a restart takes the turn again

    from dog1_pi.link import Fault                  # the app names every fault the firmware raises

    codes = re.search(r"enum class FaultCode[^{]*\{([^}]*)\}", (ROOT / "firmware/include/safety.h").read_text())
    for name, value in re.findall(r"(\w+) = (\d+)", codes.group(1)):
        assert Fault[re.sub(r"(?<!^)(?=[A-Z])", "_", name).upper()] == int(value), name


NONFINITE_CPP = r"""
#include <cmath>
#include <cstdio>
#include <cstring>
#include "odrive_can.h"
using namespace dog1::odrive;
int main() {
  Frame f{};
  f.len = 8;
  const float bad[3] = {NAN, INFINITY, -INFINITY};
  float a = 0.0f, b = 0.0f;
  int ok = 0;
  for (float v : bad) {
    f.id = arbitrationId(3, kEncoderEstimates);
    std::memset(f.data, 0, 8); std::memcpy(f.data, &v, 4); ok += parseEncoder(f, a, b);
    std::memset(f.data, 0, 8); std::memcpy(f.data + 4, &v, 4); ok += parseEncoder(f, a, b);
    f.id = arbitrationId(3, kGetIq); ok += parseIq(f, a, b);
    f.id = arbitrationId(1, kGetVbus); std::memcpy(f.data, &v, 4); ok += parseVbus(f, a);
  }
  const float g = 1.5f;
  f.id = arbitrationId(3, kEncoderEstimates);
  std::memcpy(f.data, &g, 4); std::memcpy(f.data + 4, &g, 4);
  std::printf("%d %d\n", ok, parseEncoder(f, a, b) ? 1 : 0);
  return 0;
}
"""


def test_a_driver_out_of_closed_loop_faults_and_bad_readings_are_refused(tmp_path):
    """Neon review 2026-12-02 C28. The heartbeat carries the axis state (0.5.1 can_simple.cpp:399); a driver whose
    closed-loop request was lost, or that dropped to idle with no error, left one joint limp with no fault (D38's
    'not done'). In Active or Holding, a heartbeat sent a feedback timeout or more after arming that is not closed
    loop faults `driver_idle` with its node. Encoder, current and bus readings that are not finite are refused,
    and a driver heard again after a silence shows its last trusted reading until its heartbeat judges it."""
    closed, idle = 8, 1
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def armed():
        s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), feedback)
        for n in range(1, 13):
            s.heartbeat(n, 0, 0, idle)
            s.encoder(n, 0)
        s.command(0, False)
        s.command(10, True)
        assert s.update(10) == 1
        return s

    def beat(s, t, state_of=lambda n: closed, command=True):
        for n in range(1, 13):
            s.heartbeat(n, t, 0, state_of(n))
            s.encoder(n, t)
        if command:
            s.command(t, True)
        return s.update(t)

    s = armed()
    assert all(beat(s, t) == 1 for t in range(20, 1000, 50))
    s = armed()
    assert beat(s, 20, lambda n: idle) == 1                 # a heartbeat sent before the request took effect
    s = armed()
    modes = [(t, beat(s, t, lambda n: idle if n == 4 else closed)) for t in range(20, 600, 50)]
    first = next(t for t, m in modes if m == 3)
    assert 10 + feedback <= first <= 10 + feedback + 60, modes
    assert (s.fault(), s.fault_node()) == (7, 4)
    s = armed()                                             # dropping out later, in Holding
    assert beat(s, 300) == 1
    mode = 1
    for t in range(350, 700, 50):
        mode = beat(s, t, command=False)
    assert mode == 2
    assert beat(s, 700, lambda n: idle if n == 9 else closed, command=False) == 3
    assert (s.fault(), s.fault_node()) == (7, 9)

    src, exe = tmp_path / "x.cpp", tmp_path / "x"
    src.write_text(NONFINITE_CPP)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    f"-I{ROOT / 'firmware' / 'include'}", str(src), str(ROOT / "firmware" / "src" / "odrive_can.cpp"),
                    "-o", str(exe)], check=True)
    assert subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split() == ["0", "1"]

    gap = feedback + 100
    driver, dj, motor, t = _started_and_moved(1.0, np.radians(30.0))
    before = dj.joint()
    assert dj.reading(float("nan"), t + 10) and dj.joint() == pytest.approx(before, abs=1e-5)
    restarted = FakeDriver(motor)
    dj.reading(restarted.count(motor), t + gap)             # unjudged: -7.5 deg would show here before
    assert dj.joint() == pytest.approx(before, abs=1e-5)
    assert not dj.heartbeat(0, t + gap + 20)


def test_a_blinded_range_sensor_blocks_forward_walking():
    """Neon review 2026-12-02 C29 (1): the range sensor looks down at the floor, so a healthy one always has a
    return. A reading the sensor marks invalid (covered, blinded, no return) refreshed the staleness timer, so a
    sensor that stayed invalid never blocked and the robot walked forward blind. Only a valid reading counts as
    data now: invalid ones for TOF_STALE_MS block, as a missing sensor does."""
    period, stale = int(P.TOF_PERIOD_MS), int(P.TOF_STALE_MS)
    floor = fw.obstacle_threshold(0.0) + 50.0          # a flat-ground return, longer than the trigger
    o = fw.ObstacleStop()
    assert o.blocked(0)                                 # never answered
    for t in range(0, 200, period):
        o.on_reading(t, True, floor, 0.0)
    assert not o.blocked(200)
    for t in range(200, 200 + 2 * stale, period):
        o.on_reading(t, False, 0.0, 0.0)
    assert o.blocked(200 + 2 * stale - period)
    t = 200 + 2 * stale
    o.on_reading(t, True, floor, 0.0)
    assert not o.blocked(t + 1)
    for k in range(1, 50):                              # an odd invalid reading between valid ones does not block
        o.on_reading(t + k * period, k % 2 == 0, floor, 0.0)
        assert not o.blocked(t + k * period + 1), k
    t += 50 * period
    o.on_reading(t, True, 300.0, 0.0)                   # an obstacle blocks for OBSTACLE_CLEAR_MS
    assert o.blocked(t + int(P.OBSTACLE_CLEAR_MS) - period)
    o = fw.ObstacleStop()                               # a negative range marked valid is not data either (dog1-code-5 R1)
    o.on_reading(0, True, floor, 0.0)
    for t in range(period, 2 * stale, period):
        o.on_reading(t, True, -1.0, 0.0)
    assert o.blocked(2 * stale)


def test_held_back_readings_and_non_finite_inputs_count_as_nothing():
    """Neon re-check 2026-12-02. dog1-code-1 F3: a count held back after a silence still marked the driver's
    encoder fresh, so arming could capture the pose from before the silence. dog1-code-5 R3: an infinite Iq read
    as infinite torque and latched foot contact; a huge gait step overflowed the phase to NaN for good."""
    dj = fw.DriverJoint()
    dj.reading(0.1, 0)
    assert dj.kept()
    dj.heartbeat(0, 0)
    dj.reading(0.2, 10 + int(P.DRIVER_FEEDBACK_TIMEOUT_MS))  # heard again after a silence: held back
    assert not dj.kept()
    dj.reading(float("nan"), 20 + int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    assert not dj.kept()
    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    assert "if (gJoint[indexOf(node)].kept()) gSupervisor.onEncoder(node, rx_ms);" in main
    assert fw.joint_torque_from_iq(float("inf")) == 0.0 and fw.joint_torque_from_iq(float("-inf")) == 0.0
    g = fw.Gait()
    g.step(1e38, 300.0, 0.0, 0.0, True)
    feet = g.step(0.001, 300.0, 0.0, 0.0, True)
    assert np.all(np.isfinite(feet))


def test_driver_settings_name_every_mode_and_order_the_watchdog():
    """Neon review 2026-12-02 M24 (xdrive_config). A board left in velocity control, trap-trajectory input, another
    CAN protocol or extended ids by earlier bench work passed every check, since the script neither set nor read
    those settings; their 0.5.1 defaults are right, so setting them costs nothing. Stage 2 enabled the watchdog
    before its timeout. The axis1 note came after the axis1 lines it tells the tester to skip, and the check
    stage read axis1 unconditionally, which raises on a single-axis build. The encoder CS pin is read before it
    is overwritten. Not changed: stage 2's reboot, since 0.5.1's save_configuration() does not reboot
    (main.cpp 43-61; only erase_configuration() resets)."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("xdrive_config", ROOT / "firmware" / "xdrive_config.py")
    xc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(xc)
    s = {n: v for n, v, _ in xc.settings(5)}
    assert s["odrv0.axis0.motor.config.motor_type"] == "MOTOR_TYPE_HIGH_CURRENT"
    assert s["odrv0.axis0.controller.config.control_mode"] == "CONTROL_MODE_POSITION_CONTROL"
    assert s["odrv0.axis0.controller.config.input_mode"] == "INPUT_MODE_PASSTHROUGH"
    assert s["odrv0.can.config.protocol"] == "PROTOCOL_SIMPLE"
    assert s["odrv0.axis0.config.can_node_id_extended"] is False
    w = [n for n, _, _ in xc.watchdog()]
    assert w.index("odrv0.axis0.config.watchdog_timeout") < w.index("odrv0.axis0.config.enable_watchdog")
    first = xc.render(5).splitlines()
    note = next(i for i, ln in enumerate(first) if "no odrv0.axis1?" in ln)
    assert note < min(i for i, ln in enumerate(first) if ln.startswith("odrv0.axis1."))
    cs = next(i for i, ln in enumerate(first) if "abs_spi_cs_gpio_pin = " in ln)
    assert first[cs - 1].split("#")[0].strip() == \
        "print('factory abs_spi_cs_gpio_pin:', odrv0.axis0.encoder.config.abs_spi_cs_gpio_pin)"
    assert "odrv0.reboot()" in xc.render(5, stage="watchdog")
    for ln in xc.render(5, stage="check").splitlines()[1:]:
        if "odrv0.axis1." in ln and ln.lstrip().startswith("("):
            assert "not hasattr(odrv0, 'axis1') or " in ln, ln


def test_driver_settings_read_back_catches_a_small_gain_error():
    """Neon review 2026-12-02 C29 (2): stage 3 compared every float with an absolute 1e-3, which is 1.3% of
    vel_gain. A board holding each value as float32 must pass; one 1% off vel_gain, or left at the 0.5.1
    default torque_constant, must not."""
    import importlib.util
    import struct
    import types

    spec = importlib.util.spec_from_file_location("xdrive_config", ROOT / "firmware" / "xdrive_config.py")
    xc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(xc)

    def f32(v: float) -> float:
        return struct.unpack("<f", struct.pack("<f", v))[0]

    enums = {
        "PROTOCOL_SIMPLE": 1,
        "MOTOR_TYPE_HIGH_CURRENT": 0,
        "ENCODER_MODE_SPI_ABS_AMS": 257,
        "CONTROL_MODE_POSITION_CONTROL": 3,
        "INPUT_MODE_PASSTHROUGH": 1,
    }

    def board(overrides=None):
        root = types.SimpleNamespace()
        items = [
            ("odrv0.can.config.baud_rate", P.CAN_BAUD),
            *((n, v) for n, v, _ in xc.settings(5) + xc.watchdog()),
            ("odrv0.axis0.motor.config.pre_calibrated", True),
            ("odrv0.axis0.encoder.config.pre_calibrated", True),
        ]
        for name, value in items:
            value = (overrides or {}).get(name, value)
            if isinstance(value, str) and value in enums:
                value = enums[value]
            elif isinstance(value, float):
                value = f32(value)
            obj, parts = root, name.split(".")[1:]
            for p in parts[:-1]:
                if not hasattr(obj, p):
                    setattr(obj, p, types.SimpleNamespace())
                obj = getattr(obj, p)
            setattr(obj, parts[-1], value)
        return root

    script = xc.render(5, stage="check")
    floats = [ln for ln in script.splitlines() if "abs(" in ln]

    def ok(odrv0) -> bool:
        try:
            exec(compile(script, "<odrivetool>", "exec"), {"odrv0": odrv0, **enums})
            return True
        except AssertionError:
            return False

    vg = "odrv0.axis0.controller.config.vel_gain"
    v = {n: val for n, val, _ in xc.settings(5)}[vg]
    assert len(floats) >= 8 and ok(board())
    assert not ok(board({vg: v * 1.01}))
    assert not ok(board({"odrv0.axis0.motor.config.torque_constant": 0.04}))


def test_no_clear_for_a_lost_or_heartbeat_silent_driver():
    """Neon review 2026-12-02 M24 (cross-repo, a69ff84): mayClear() looked only at the last frame of either kind, so
    Clear_Errors went to a driver already turn_lost (wiping the error word that showed what happened), to one
    whose heartbeats had stopped while its encoder answers went on, and to one never heard to heartbeat at all.
    A clear now needs a heartbeat within the feedback timeout and the turn not lost."""
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)
    driver, dj, motor, t = _started_and_moved(1.0, np.radians(10.0))
    assert dj.may_clear(t + 50)

    # heartbeats stop at 1000, readings go on: no clear once the last heartbeat is a feedback timeout old
    for t2 in range(t + 10, t + 600, 10):
        dj.reading(driver.count(motor), t2)
        if t2 - 1000 >= feedback:
            assert not dj.may_clear(t2 + 1), t2

    # readings only, no heartbeat ever
    dj2 = fw.DriverJoint(0.0)
    for t2 in range(0, 300, 10):
        dj2.reading(0.0, t2)
        assert not dj2.may_clear(t2 + 1), t2

    # a lost turn is never cleared, however fresh the driver
    driver, dj, motor, t = _started_and_moved(1.0, np.radians(30.0))
    back = t + int(P.DRIVER_RESTART_GAP_MS)
    assert not dj.heartbeat(0, back)
    for t2 in range(back + 10, back + 500, 10):
        dj.reading(driver.count(motor), t2)
        if t2 % 100 == 0:
            dj.heartbeat(0, t2)
        assert dj.lost() and not dj.may_clear(t2 + 1), t2


def test_the_idle_repeat_clears_only_watchdog_and_estop():
    """Neon review 2026-12-02 dog1 minor (main.cpp:86-90, safety-joints #8). In Idle the firmware sent Clear_Errors to
    every driver every 100 ms, wiping a real fault (over-temperature 0x40000, encoder failed 0x100) before anyone
    saw it. The repeat now clears only what a driver latches by itself: its watchdog (0x800) and the e-stop (0x4000).
    A real fault stays, refuses the arm with its node, and goes only with the operator's Clear fault."""
    driver, dj, motor, t = _started_and_moved(1.0, np.radians(5.0))
    # 0 is False since the re-check (dog1-code-2 F1): a clear sent on a word of 0 wipes a fault latched since
    for err, ok in ((0, False), (WATCHDOG_EXPIRED, True), (0x4000, True), (0x4800, True), (0x40000, False),
                    (0x100, False), (0x4000 | 0x40000, False)):
        t += 10
        dj.heartbeat(err, t)
        assert dj.may_clear(t + 1)
        assert dj.idle_clearable(t + 1) is ok, hex(err)
    main = (ROOT / "firmware/src/main.cpp").read_text()
    idle = main.split("if (gMode == Mode::Idle && gOutCount == 0 && nowMs - gLastIdleMs", 1)[1].split("\n  }\n", 1)[0]
    assert "idleClearAll(nowMs);" in idle and "clearAll(nowMs);" not in idle.replace("idleClearAll(nowMs);", "")


def test_receive_loops_are_capped_and_leaving_joint_mode_settles():
    """Neon review 2026-12-02 dog1 minors. (1) The CAN and serial receive loops drained without limit, so a flood
    could hold off the supervisor and the e-stop repeat; each pass now reads at most a fixed number. (2) Switching
    from joint mode to stand or trot while armed slewed at the full 15 rad/s into whatever the gait last held;
    it now settles at the arming rate from a reset gait, as every entry to Active does."""
    main = (ROOT / "firmware/src/main.cpp").read_text()
    loop = main.split("void loop()", 1)[1]
    assert "n < kCanReadsPerPass && dog1::canhw::read(f)" in loop
    link = main.split("void readLink", 1)[1].split("\n}\n", 1)[0]
    assert "n < kLinkBytesPerPass" in link
    tick = main.split("void controlTick", 1)[1].split("\n}\n", 1)[0]
    assert "(gLastGait == lk::GaitMode::Joint) != joint_mode" in tick
    assert "gSettling = true;" in tick and "gGait.reset();" in tick


def test_the_following_window_survives_the_millisecond_counter_wrap():
    """Neon review 2026-12-02 dog1 minor (safety.cpp:86). The window's slot was now / 100 ms, which jumps from
    42949672 to 0 when millis() wraps after 49.7 days and emptied every slot: a jam straddling the wrap needed a
    fresh 100 ms past the limit. Slots now advance by elapsed time."""
    import math

    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    s.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
             int(P.FOLLOW_ERROR_WINDOW_MS))
    base = 2 ** 32 - 70
    for n in range(1, 13):
        s.heartbeat(n, base)
        s.encoder(n, base)
    s.command(base, False)  # enable off first: a reset supervisor arms only on an edge it saw
    s.command(base, True)
    s.motion(base, 0.0)
    assert s.update(base) == 1
    mode, k = 1, 0
    for k in range(1, 170):
        t = (base + k) & 0xFFFFFFFF
        if k % 10 == 0:
            for n in range(1, 13):
                s.heartbeat(n, t)
                s.encoder(n, t)
            s.command(t, True)
        s.motion(t, 0.0, 0.3 if k <= 130 else 0.0, 4)   # past the limit for 130 ms across the wrap
        mode = s.update(t)
        if mode == 3:
            break
    assert mode == 3 and (s.fault(), s.fault_node()) == (5, 4) and k <= 105, (mode, k)


def test_first_reading_takes_the_turn_nearest_zero():
    """The AS5047P is absolute over one motor turn, 37.5 deg at the joint (D43). A driver that starts
    reports its angle within that turn, so the firmware takes the turn nearest the calibrated zero.
    Without it a zero near a turn boundary reads a leg 2 deg off zero as 35 deg off."""
    turn = 2 * np.pi / P.CAPSTAN_RATIO                  # one motor turn at the joint, rad
    for zero in (0.02, 0.5, 0.97, 3.3, -1.9):
        for delta in np.linspace(-0.45, 0.45, 19):
            dj = fw.DriverJoint(zero)
            dj.reading((zero + delta) % 1.0, 0)    # the driver's first reading: one turn's worth
            assert dj.joint() == pytest.approx(delta * turn, abs=1e-4), (zero, delta)
    # past half a turn (18.75 deg at the joint) the wrong turn is taken: hence the power-up rule
    dj = fw.DriverJoint(0.0)
    dj.reading(0.6, 0)
    assert dj.joint() == pytest.approx(-0.4 * turn, abs=1e-5)


def test_arming_settles_slowly_from_the_captured_pose():
    """Arming used to drive every leg from wherever it hung to the stance at 15 rad/s in the same tick
    (D44). Now stepTargets itself selects ARM_SPEED_MAX_RAD_S when settling=True and
    JOINT_SPEED_MAX_RAD_S when settling=False (OPUS-R4-6), main.cpp passes gSettling into it,
    and a leg folded far outside its limits cannot arm."""
    dt = 0.001
    stance = np.array([fw.ik(leg, fw.neutral(leg)) for leg in range(4)])
    captured = stance + np.radians([[5.0, -40.0, 35.0]] * 4)
    assert all(fw.allowed(leg, captured[leg]) for leg in range(4))
    arm_step = P.ARM_SPEED_MAX_RAD_S * dt
    t, ticks = captured.copy(), 0
    while True:
        prev = t
        t, reached, rejected = fw.step_targets(t, stance, [True] * 4, dt, settling=True)
        assert rejected == 0 and np.abs(t - prev).max() <= arm_step + 1e-6
        ticks += 1
        if reached:
            break
        assert ticks < 5000
    assert np.allclose(t, stance, atol=1e-5)
    assert ticks >= 690, f"40 deg settle took only {ticks} ms (expected >= 690 ms at 1 rad/s)"

    # With settling=False, stepTargets must advance at the full JOINT_SPEED_MAX_RAD_S * dt rate.
    fast_step = P.JOINT_SPEED_MAX_RAD_S * dt
    t_fast, reached_fast, rejected_fast = fw.step_targets(captured, stance, [True] * 4, dt, settling=False)
    assert not reached_fast and rejected_fast == 0
    assert np.abs(t_fast - captured).max() == pytest.approx(fast_step, rel=1e-4)

    # Pin main.cpp controlTick wiring so gSettling cannot be dropped in firmware.
    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    tick_src = main_src.split("void controlTick", 1)[1].split("\n}\n", 1)[0]
    assert "dog1::stepTargets(gTarget, req, have, kDt, gSettling, gRejected)" in tick_src

    _, reached, rejected = fw.step_targets(captured, stance, [True, True, False, True], dt, settling=True)
    assert not reached and rejected == 1

    edge = np.radians([0.0, 62.0, 30.0])        # just past joint A's +60: may arm
    folded = np.radians([0.0, 80.0, -70.0])     # far outside: may not
    assert not fw.allowed(0, edge) and fw.arm_pose_allowed(0, edge) and not fw.arm_pose_allowed(0, folded)

    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    for n in range(1, 13):
        s.heartbeat(n, 0, 0)
        s.encoder(n, 0)
    s.arm_pose(False, 4)
    s.command(0, False)
    s.command(10, True)
    assert s.update(10) == 3 and s.fault() == 3 and s.fault_node() == 4


def test_driver_watchdog_is_fed_in_every_mode():
    """A driver whose watchdog trips goes idle (D38). The firmware addresses every node at the
    encoder poll rate in every mode, so the watchdog must outlast a few poll periods."""
    assert 1.0 / P.ENCODER_FEEDBACK_RATE_HZ * 3 <= P.DRIVER_WATCHDOG_S < P.COMMAND_TIMEOUT_MS / 1000.0
    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    setup = main[main.index("void setup()"):main.index("void loop()")]
    assert "setAllAxes(od::kIdle)" in setup


def test_driver_settings():
    """docs/calibration.md section 1 runs firmware/xdrive_config.py on every driver (D40). ODrive 0.5.1's
    defaults fault the trot (vel_limit 2 turn/s), assume 7 pole pairs and leave the watchdog off."""
    import importlib.util
    import math

    spec = importlib.util.spec_from_file_location("xdrive_config", ROOT / "firmware" / "xdrive_config.py")
    xc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(xc)
    s = {name.split(".", 1)[1]: value for name, value, _ in xc.settings(5)}
    assert not any(".config.can." in n for n in s), "0.5.2 names; the board runs 0.5.1 (D37)"
    assert s["axis0.config.can_node_id"] == 5
    assert 2 * s["axis0.config.can_heartbeat_rate_ms"] <= P.DRIVER_FEEDBACK_TIMEOUT_MS
    # C3 (check 2026-12-02): 0.5.1's can.config.baud_rate is read-only, set_baud_rate() sets it; axis1 exists on
    # every stock 0.5.1 board with node id 1 and a heartbeat, so it is moved off the bus unconditionally
    first = xc.render(5)
    assert "baud_rate =" not in first and f"odrv0.can.set_baud_rate({P.CAN_BAUD})" in first.splitlines()[1]
    assert s["axis1.config.can_node_id"] == 63 and s["axis1.config.can_heartbeat_rate_ms"] == 0
    assert not any(line.lstrip().startswith("#") and "axis1.config.can_node_id" in line for line in first.splitlines())
    # C4: the watchdog comes after the calibration, which it would stop; C6: the last stage reads it back
    assert not any("watchdog" in n for n in s)
    w = {name.split(".", 1)[1]: value for name, value, _ in xc.watchdog()}
    assert w["axis0.config.enable_watchdog"] is True and w["axis0.config.watchdog_timeout"] == P.DRIVER_WATCHDOG_S
    assert "odrv0.axis0.config.enable_watchdog = True" in xc.render(5, stage="watchdog")
    check_script = xc.render(5, stage="check")
    check_entries = [ln.strip() for ln in check_script.splitlines() if ln.startswith("    (")]
    assert "('odrv0.axis0.config.enable_watchdog', odrv0.axis0.config.enable_watchdog == True)," in check_entries
    assert f"('odrv0.can.config.baud_rate', odrv0.can.config.baud_rate == {P.CAN_BAUD})," in check_entries
    assert "('odrv0.axis1.config.can_node_id', not hasattr(odrv0, 'axis1') or odrv0.axis1.config.can_node_id == 63)," in check_entries
    assert "('odrv0.axis0.encoder.config.pre_calibrated', odrv0.axis0.encoder.config.pre_calibrated == True)," in check_entries
    assert len(check_entries) == len(s) + len(w) + 3
    assert not any("odrv0." in ln and " = " in ln for ln in check_script.splitlines())
    slew_turns = P.JOINT_SPEED_MAX_RAD_S * P.CAPSTAN_RATIO / (2 * math.pi)
    assert s["axis0.controller.config.vel_limit"] >= 1.25 * slew_turns
    assert s["axis0.controller.config.vel_limit"] * 1.2 < P.MOTOR_KV * P.DRIVER_UNDERVOLTAGE_V / 60
    assert s["axis0.motor.config.current_lim"] == P.DRIVER_CURRENT_LIM_A
    assert dict((n.split(".", 1)[1], v) for n, v, _ in xc.settings(5, True))["axis0.motor.config.current_lim"] \
        == round(P.DRIVER_CURRENT_LIM_A / 2, 1)
    k = P.CAPSTAN_RATIO ** 2 * P.CAPSTAN_EFFICIENCY / (2 * math.pi)
    vg, pg = s["axis0.controller.config.vel_gain"], s["axis0.controller.config.pos_gain"]
    assert abs(vg * k - P.SIM_JOINT_KV) < 1e-3 and abs(vg * pg * k - P.SIM_JOINT_KP) < 0.05
    assert 6 * 4.2 < s["config.dc_bus_overvoltage_trip_level"] < 28 and s["config.dc_bus_undervoltage_trip_level"] >= 6 * 3.0
    assert s["config.brake_resistance"] == 0 and s["config.dc_max_negative_current"] < 0
    for bad in (0, 13):
        with pytest.raises(ValueError):
            xc.settings(bad)


LINK_CPP = r"""
#include <cfenv>
#include <cmath>
#include <cstdio>
#include <cassert>
#include "link.h"
using namespace dog1::link;
static void hex(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; ++i) std::printf("%02x", b[i]); std::printf("\n"); }
int main() {
  Command c{};
  c.seq = 7; c.flags = 3; c.gait = GaitMode::Trot; c.vx_mm_s = -300; c.vy_mm_s = 120; c.wz_mrad_s = -450;
  for (int i = 0; i < 12; ++i) c.joint_mrad[i] = static_cast<int16_t>(i * 100 - 600);
  c.joint_mrad[3] = 0xC0; c.joint_mrad[4] = 0xDB;
  Sync s{0xC0};
  Sync s2{0xDB};
  Telemetry t{};
  t.seq = 200; t.mode = 2; t.fault = 1; t.fault_node = 11; t.gait = 1; t.status = 0x2B;
  t.roll_mrad = -123; t.pitch_mrad = 456; t.range_mm = 0xC0DB;
  for (int i = 0; i < 12; ++i) t.joint_mrad[i] = static_cast<int16_t>(-50 * i);
  t.ack_flags = static_cast<uint8_t>(kAckCmdValid | kAckSyncValid);
  t.cmd_ack = 0xC0;
  t.sync_ack = 0xDB;
  t.ext_flags = kExtBatteryKnown;
  uint8_t buf[128];
  hex(buf, encodeCommand(c, buf, sizeof buf));
  hex(buf, encodeSync(s, buf, sizeof buf));
  hex(buf, encodeSync(s2, buf, sizeof buf));
  hex(buf, encodeTelemetry(t, buf, sizeof buf));

  // CARBON-R53-2 (LNK-3): pre-lroundf extreme-float clamp in toMrad() must clamp without
  // FE_INVALID / FE_OVERFLOW on both 64-bit ARM/x86 hosts and 32-bit Teensy targets.
  const float pos_extreme[] = {32.767f, 32.768f, 100.0f, 1e20f, 3e38f};
  for (float v : pos_extreme) {
    std::feclearexcept(FE_ALL_EXCEPT);
    volatile float x = v;
    assert(toMrad(x) == kMradMax);
    assert(std::fetestexcept(FE_INVALID | FE_OVERFLOW) == 0);
  }
  const float neg_extreme[] = {-32.767f, -32.768f, -100.0f, -1e20f, -3e38f};
  for (float v : neg_extreme) {
    std::feclearexcept(FE_ALL_EXCEPT);
    volatile float x = v;
    assert(toMrad(x) == kMradMin);
    assert(std::fetestexcept(FE_INVALID | FE_OVERFLOW) == 0);
  }
  assert(toMrad(NAN) == kNoReadingMrad);
  assert(toMrad(INFINITY) == kNoReadingMrad);
  assert(toMrad(-INFINITY) == kNoReadingMrad);
  // Emit tie-value and range grid for I-14 Python/C++ toMrad exact parity check.
  for (int k = -10000; k <= 10000; ++k) {
    const float r = static_cast<float>(static_cast<double>(k) * 0.0005);
    std::printf("T %d %d\n", k, static_cast<int>(toMrad(r)));
  }
  return 0;
}
"""


def test_link_codec_matches_cpp(tmp_path):
    from dog1_pi.link import (
        ACK_CMD_VALID, ACK_SYNC_VALID, EXT_BATTERY_KNOWN, Command, GaitMode, SlipDecoder, Sync, Telemetry, crc16,
        to_mrad,
    )

    assert crc16(b"123456789") == 0x29B1
    src, exe = tmp_path / "x.cpp", tmp_path / "x"
    src.write_text(LINK_CPP)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
                    f"-I{ROOT / 'firmware' / 'include'}", str(src), str(ROOT / "firmware" / "src" / "link.cpp"),
                    "-o", str(exe)], check=True)
    lines = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.splitlines()
    out = lines[:4]
    j = [i * 100 - 600 for i in range(12)]
    j[3], j[4] = 0xC0, 0xDB
    cmd = Command(7, 3, GaitMode.TROT, -300, 120, -450, tuple(j))
    syn1 = Sync(0xC0)
    syn2 = Sync(0xDB)
    tel = Telemetry(200, 2, 1, 11, 1, 0x2B, -123, 456, 0xC0DB, tuple(-50 * i for i in range(12)),
                    ACK_CMD_VALID | ACK_SYNC_VALID, 0xC0, 0xDB, EXT_BATTERY_KNOWN)
    assert cmd.encode().hex() == out[0]
    assert syn1.encode().hex() == out[1]
    assert syn2.encode().hex() == out[2]
    assert tel.encode().hex() == out[3]
    pk = SlipDecoder().feed(b"".join(bytes.fromhex(h) for h in out))
    assert Command.decode(pk[0]) == cmd
    assert Sync.decode(pk[1]) == syn1 and Sync.decode(pk[2]) == syn2
    assert Telemetry.decode(pk[3]) == tel
    assert Sync.decode(pk[0]) is None and Command.decode(pk[1]) is None
    bad_sync = bytearray(pk[1])
    bad_sync[-1] ^= 0x01
    assert Sync.decode(bytes(bad_sync)) is None

    # I-14: exact float32/lroundf tie parity across 20,001 half-mrad steps (0 mismatches).
    tie_lines = lines[4:]
    assert len(tie_lines) == 20001
    for line in tie_lines:
        tag, k_s, cpp_s = line.split()
        assert tag == "T"
        r = float(int(k_s) * 0.0005)
        assert to_mrad(r) == int(cpp_s), (k_s, r, to_mrad(r), cpp_s)

def _trot_joints(vx: float, secs: float = 4.0) -> np.ndarray:
    """The firmware gait's joint targets at 1 ms, after a second to get going: [t, leg, joint]."""
    g = fw.Gait()
    out = []
    for _ in range(int(secs * 1000)):
        feet = g.step(0.001, vx, 0.0, 0.0, True)
        out.append([fw.ik(leg, feet[leg]) for leg in range(4)])
    return np.array(out)[1000:]


def test_a_jammed_joint_faults_in_a_trot():
    """C5 (check 2026-12-02): a joint frozen anywhere in the trot's cycle, one pitch joint or both, at slow
    and full speed, faults `following` with its node, because the time the target spends past the limit is
    summed over a window; the target swings back past a stuck joint every period, so no single stretch is
    long. A frozen joint the target never leaves by more than the limit plus 0.05 rad is not asked for."""
    import math

    tick = int(1000 / P.CONTROL_RATE_HZ)
    lim = P.FOLLOW_ERROR_MAX_RAD
    cases = slowest = 0
    for vx in (120.0, 300.0, float(P.GAIT_SPEED_MAX_MM_S)):
        q = _trot_joints(vx)
        for leg in (0, 3):
            for js in ((1,), (2,), (1, 2)):
                for t0 in range(0, 500, 25):
                    err = np.max([np.abs(q[t0:t0 + 2500, leg, j] - q[t0, leg, j]) for j in js], axis=0)
                    if err.max() < lim + 0.05:
                        continue
                    node = 1 + 3 * leg + js[-1]
                    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
                    s.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), lim, int(P.FOLLOW_ERROR_MS), int(P.FOLLOW_ERROR_WINDOW_MS))
                    s.command(0, False)  # enable off first: a reset supervisor arms only on an edge it saw
                    mode = None
                    for t in range(0, 2500, tick):
                        if t % 50 == 0:
                            for n in range(1, 13):
                                s.heartbeat(n, t)
                                s.encoder(n, t)
                            s.command(t, True)
                        s.motion(t, 0.0, float(err[t]), node)
                        mode = s.update(t)
                        if mode == 3:
                            break
                    cases += 1
                    assert mode == 3 and (s.fault(), s.fault_node()) == (5, node), (vx, leg, js, t0)
                    slowest = max(slowest, t)
    assert cases >= 200 and slowest <= 2000, (cases, slowest)


def test_tilt_and_following_error_fault_after_their_hold_time():
    """D45: a tipped body or a joint held far from its target faults; brief ones do not."""
    import math

    def armed():
        s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
        s.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
                 int(P.FOLLOW_ERROR_WINDOW_MS))
        for node in range(1, 13):
            s.heartbeat(node, 0)
            s.encoder(node, 0)
        s.command(0, False)  # enable off first: a reset supervisor arms only on an edge it saw
        s.command(0, True)
        assert s.update(0) == 1
        return s

    def run(s, t0, t1, tilt=0.0, follow=0.0, node=0):
        for t in range(t0, t1, 5):
            for n in range(1, 13):
                s.heartbeat(n, t)
                s.encoder(n, t)
            s.command(t, True)
            s.motion(t, tilt, follow, node)
            mode = s.update(t)
        return mode

    over = math.radians(P.TILT_FAULT_DEG) + 0.05
    s = armed()
    assert run(s, 5, 5 + int(P.TILT_FAULT_MS) - 20, tilt=over) == 1   # a stumble
    assert run(s, 200, 400) == 1
    assert run(s, 400, 400 + int(P.TILT_FAULT_MS) + 20, tilt=over) == 3
    assert (s.fault(), s.fault_node()) == (4, 0)

    s = armed()
    big = P.FOLLOW_ERROR_MAX_RAD + 0.05
    assert run(s, 5, 5 + int(P.FOLLOW_ERROR_MS) - 20, follow=big, node=7) == 1
    assert run(s, 85, 700) == 1
    assert run(s, 700, 700 + int(P.FOLLOW_ERROR_MS) + 20, follow=big, node=7) == 3
    assert (s.fault(), s.fault_node()) == (5, 7)

    s = armed()  # a NaN tilt (no IMU data) faults imu_stale after the same hold (Neon review 2026-12-02, C31)
    assert run(s, 5, 5 + int(P.TILT_FAULT_MS) + 20, tilt=float("nan")) == 3 and s.fault() == 8


def test_a_tipped_robot_faults_even_when_its_imu_comes_and_goes():
    """Neon re-check 2026-12-02 dog1-code-2 F2. Tipped and unknown each had a hold timer, and each reset the other:
    a robot tipped past the limit whose IMU answered every 100 ms (fresh for 50 ms, stale for 50 ms) never faulted.
    One timer now runs while the body is tipped or its tilt unknown, reset only by a level reading, and the fault
    is Tilt if any reading in that time was tipped."""
    import math

    hold = int(P.TILT_FAULT_MS)
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    s.limits(math.radians(P.TILT_FAULT_DEG), hold, P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
             int(P.FOLLOW_ERROR_WINDOW_MS))
    for n in range(1, 13):
        s.heartbeat(n, 0)
        s.encoder(n, 0)
    s.command(0, False)  # enable off first: a reset supervisor arms only on an edge it saw
    s.command(0, True)
    s.motion(0, 0.0)
    assert s.update(0) == 1
    tipped = math.radians(P.TILT_FAULT_DEG) + 0.2
    mode, t = 1, 0
    while mode == 1 and t < 2000:
        t += 5
        for n in range(1, 13):
            s.heartbeat(n, t)
            s.encoder(n, t)
        s.command(t, True)
        s.motion(t, tipped if (t // 50) % 2 == 0 else float("nan"))
        mode = s.update(t)
    assert mode == 3 and s.fault() == 4 and t <= hold + 10, (mode, s.fault(), t)


def test_nothing_moves_until_every_driver_reports_closed_loop():
    """Neon re-check 2026-12-02 dog1-code-1 F2. Armed, controlTick ran at once while a driver whose closed-loop
    request was lost stayed limp for the 200 ms before DriverIdle: eleven joints walking beside one limp one. The
    supervisor now says when every driver has sent a closed-loop heartbeat since the arming, and controlTick (and
    the simulator) move nothing before."""
    closed, idle = 8, 1
    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    for n in range(1, 13):
        s.heartbeat(n, 0, 0, idle)
        s.encoder(n, 0)
    assert s.closed_loop_confirmed()  # not armed: nothing to wait for
    s.command(0, False)
    s.command(10, True)
    assert s.update(10) == 1 and not s.closed_loop_confirmed()
    for n in range(1, 12):
        s.heartbeat(n, 20 + n, 0, closed)
    s.heartbeat(12, 40, 0, idle)
    assert not s.closed_loop_confirmed()
    s.heartbeat(12, 60, 0, closed)
    assert s.closed_loop_confirmed()
    for n in range(1, 13):
        s.encoder(n, 80)
    assert s.update(80) == 1
    s.heartbeat(5, 100, 0, idle)  # drops to idle after it confirmed: a fault at once, not 200 ms after arming (dog1-code-6 F3)
    assert s.update(100) == 3 and s.fault_node() == 5
    main = (ROOT / "firmware/src/main.cpp").read_text()
    tick = main.split("void controlTick(uint32_t now_ms) {", 1)[1]
    assert tick.lstrip().split("\n")[0].startswith("//") and "if (!gSupervisor.closedLoopConfirmed()) return;" in tick.split("const bool joint_mode", 1)[0]
    assert "self.sup.closed_loop_confirmed()" in (ROOT / "sim/sim_server.py").read_text()


def test_no_arming_or_walking_without_the_imu():
    """Neon review 2026-12-02 C31 (3) and the safety-joints report's #7. The tilt fault reads the IMU; with its data
    stale or missing, main.cpp passed a tilt of 0, so the robot armed and trotted with tilt protection off and a
    hang mid-walk even cleared a tilt already counting. Now an unknown tilt (NaN) refuses the arm with fault
    `imu_stale` (8), and armed, an IMU stale for TILT_FAULT_MS faults the same way. A body already tipped past
    the limit refuses the arm with `tilt` instead of energising every joint for a tick first."""
    import math

    nan = float("nan")
    hold = int(P.TILT_FAULT_MS)

    def sup():
        s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
        s.limits(math.radians(P.TILT_FAULT_DEG), hold, P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
                 int(P.FOLLOW_ERROR_WINDOW_MS))
        return s

    def tick(s, t, tilt, enable=True):
        for n in range(1, 13):
            s.heartbeat(n, t)
            s.encoder(n, t)
        s.command(t, enable)
        s.motion(t, tilt)
        return s.update(t)

    s = sup()
    assert tick(s, 0, nan, False) == 0
    assert tick(s, 10, nan) == 3 and (s.fault(), s.fault_node()) == (8, 0)

    s = sup()
    assert tick(s, 0, math.radians(P.TILT_FAULT_DEG) + 0.1, False) == 0
    assert tick(s, 10, math.radians(P.TILT_FAULT_DEG) + 0.1) == 3 and s.fault() == 4

    s = sup()
    assert tick(s, 0, 0.0, False) == 0
    assert tick(s, 10, 0.05) == 1
    mode = 1
    for t in range(20, 20 + hold - 20, 5):
        mode = tick(s, t, nan)
    assert mode == 1                                   # a short gap in the IMU data does not
    assert tick(s, 20 + hold - 15, 0.05) == 1
    for t in range(300, 300 + hold + 20, 5):
        mode = tick(s, t, nan)
    assert mode == 3 and s.fault() == 8

    main = (ROOT / "firmware/src/main.cpp").read_text()
    check = main.split("void checkMotion", 1)[1].split("\n}", 1)[0]
    assert "dog1::bodyTiltRad(imuFresh(now_ms), gRoll, gPitchUp)" in check and ": 0.0f" not in check
    # Execute the real compiled C++ helper directly: stale or non-finite axis -> NaN, 33/33 deg > 45 deg (OPUS-R16-3)
    assert math.isnan(fw.body_tilt_rad(False, 0.0, 0.0))
    assert math.isnan(fw.body_tilt_rad(True, nan, 0.0))
    assert math.isnan(fw.body_tilt_rad(True, 0.0, float("inf")))
    assert fw.body_tilt_rad(True, math.radians(33.0), math.radians(33.0)) > math.radians(P.TILT_FAULT_DEG)
    assert fw.body_tilt_rad(True, math.radians(32.0), math.radians(32.0)) < math.radians(P.TILT_FAULT_DEG)
    assert "node = i + 1 if np.isnan(err[i]) or err[i] > 0 else 0" in (ROOT / "sim/sim_server.py").read_text()


def test_the_peak_counted_following_error_is_kept_for_commissioning():
    """Neon review 2026-12-02 C31 (4): FOLLOW_ERROR_MAX_RAD (0.15 rad) sits 0.052 rad above the simulator's 0.098 rad
    trot peak, and D45 leaves it to commissioning to decide whether that margin holds on hardware, but nothing
    reported the margin. The limit stands (the owner's decision 5 covers a current-based stall check). The
    supervisor now keeps the largest counted following error since arming with its node, and the once-a-second
    USB serial line prints it, so the stand-up and slow-trot steps can read the real margin."""
    import math

    s = fw.Supervisor(int(P.COMMAND_TIMEOUT_MS), int(P.DRIVER_FEEDBACK_TIMEOUT_MS))
    s.limits(math.radians(P.TILT_FAULT_DEG), int(P.TILT_FAULT_MS), P.FOLLOW_ERROR_MAX_RAD, int(P.FOLLOW_ERROR_MS),
             int(P.FOLLOW_ERROR_WINDOW_MS))

    def drivers(t):
        for n in range(1, 13):
            s.heartbeat(n, t)
            s.encoder(n, t)

    drivers(0)
    s.command(0, False)
    s.motion(0, 0.0, 0.3, 4)                 # before arming: not counted
    assert s.update(0) == 0
    drivers(10)
    s.command(10, True)
    s.motion(10, 0.0)
    assert s.update(10) == 1
    assert s.follow_peak() == 0.0 and s.follow_peak_node() == 0
    for t, e, n in ((20, 0.05, 3), (25, 0.09, 7), (30, 0.02, 2)):
        s.motion(t, 0.0, e, n)
    assert s.follow_peak() == pytest.approx(0.09) and s.follow_peak_node() == 7
    drivers(40)
    s.command(40, False)
    assert s.update(40) == 0
    assert s.follow_peak() == pytest.approx(0.09)   # still readable after disarming
    drivers(50)
    s.command(50, True)
    s.motion(50, 0.0)
    assert s.update(50) == 1
    assert s.follow_peak() == 0.0                   # each arming starts a new peak
    main = (ROOT / "firmware/src/main.cpp").read_text()
    report = main.split("lastReport = nowMs;", 1)[1]
    usb_fmt = (ROOT / "firmware/src/usb_report.cpp").read_text()
    assert "follow peak" in usb_fmt and "followPeak()" in report and "followPeakNode()" in report


def test_gait_balance_and_obstacle_threshold_survive_bad_inputs():
    """Neon review 2026-12-02 M24 (gait, sensing). One NaN speed, NaN time step or negative time step made the gait's
    filtered speed and phase NaN for good: it never stopped moving and every foot target stayed NaN until a reset.
    A negative step did the same to the balance shift. The obstacle threshold went negative only past about
    -2.67 rad of pitch (far past the tilt fault), but nothing bounded it; it now never drops below the straight-down
    ground return less the margin, and a NaN pitch keeps the most cautious value, the range cap."""
    nan, inf = float("nan"), float("inf")
    cases = {
        "NaN speed": (0.001, nan, 0.0, 0.0, (0.0, 0.0)),
        "infinite turn": (0.001, 0.0, 0.0, inf, (0.0, 0.0)),
        "negative dt": (-P.GAIT_SPEED_FILTER_S, 300.0, 0.0, 0.0, (0.0, 0.0)),
        "NaN dt": (nan, 300.0, 0.0, 0.0, (0.0, 0.0)),
        "NaN shift": (0.001, 300.0, 0.0, 0.0, (nan, 0.0)),
    }
    for label, (dt, vx, vy, wz, shift) in cases.items():
        g = fw.Gait()
        for _ in range(300):
            g.step(0.001, 300.0, 0.0, 0.0, True)
        f = g.step(dt, vx, vy, wz, True, shift)
        assert np.isfinite(f).all(), label
        for _ in range(3000):
            f = g.step(0.001, 0.0, 0.0, 0.0, False)
        assert not g.moving and np.isfinite(f).all(), label
    b = fw.Balance()
    for dt in (-P.BALANCE_FILTER_S, nan, inf):
        assert np.isfinite(b.update(dt, True, 0.1, 0.1)).all(), dt
    floor = P.STANDING_HEIGHT_NOM + P.TOF_MOUNT_Z - P.OBSTACLE_GROUND_MARGIN
    for p in np.linspace(-3.1, 0.6, 75):
        t = fw.obstacle_threshold(float(p))
        assert floor - 1e-3 <= t <= P.OBSTACLE_RANGE_MAX, (p, t)
    assert fw.obstacle_threshold(nan) == P.OBSTACLE_RANGE_MAX


@pytest.mark.xfail(strict=True, reason="owner's call (Neon review 2026-12-02, M24): a trot stride on top of a full "
                   "balance shift does not fit the joint workspace; BALANCE_SHIFT_MAX, its per-axis clamp, "
                   "GAIT_STEP_HALF_MAX or the neutral foot point must change")
def test_the_stride_leaves_room_for_the_full_balance_shift():
    """Neon review 2026-12-02 M24 (gait): the stride gave back only |shift_x| of the D19 reach, while the feet move by
    both components and the balance clamps each axis to BALANCE_SHIFT_MAX on its own (42 mm on a diagonal). With
    the shift sideways, 28 of 48 trot cases put a foot outside the joint limits or past IK. Giving back the whole
    |shift| (now done) helps in 26 of 120 cases and costs 3% more rejections in 8 at the full diagonal shift, but
    no stride budget fixes it: at 30 mm sideways the safe half stride is about 10.6 mm, and at 30/30 mm even a trot
    in place leaves the limits. Standing is fine at every shift. The firmware guard rejects these poses (the leg
    holds its last target), so the cost is uneven steps, not a pose past the limits. Strict xfail until settled."""
    m = P.BALANCE_SHIFT_MAX
    shifts = [(m, 0.0), (-m, 0.0), (0.0, m), (0.0, -m), (m, m), (m, -m), (-m, m), (-m, -m)]
    cmds = [(600, 0, 0), (-600, 0, 0), (0, 600, 0), (0, -600, 0), (0, 0, 1), (0, 0, -1), (424, 424, 0), (0, 600, 1)]
    for shift in shifts:
        for vx, vy, wz in cmds:
            g = fw.Gait()
            for _ in range(1500):
                f = g.step(0.001, vx, vy, wz, True, shift)
                for leg in range(4):
                    q = fw.ik(leg, f[leg])
                    assert q is not None and fw.allowed(leg, q), (shift, (vx, vy, wz), leg)


def test_foot_contact_uses_the_joint_torque_the_rope_delivers():
    """Neon review 2026-12-02 M24 (sensing coverage). jointTorqueFromIq left out CAPSTAN_EFFICIENCY, which the driver
    settings (xdrive_config.gains) and D39 use, so it read 11% more joint torque than the rope delivers and the torque
    path called a foot down early. Neither it nor FootContact was reachable from the host tests. Now both are, and
    the torque is |Iq| x Kt x ratio x efficiency; contact switches on and off at its two thresholds."""
    iq = 3.0
    want = iq * P.MOTOR_KT_NM_PER_A * P.CAPSTAN_RATIO * P.CAPSTAN_EFFICIENCY
    assert fw.joint_torque_from_iq(iq) == pytest.approx(want, rel=1e-5)
    assert fw.joint_torque_from_iq(-iq) == pytest.approx(want, rel=1e-5)
    assert fw.joint_torque_from_iq(float("nan")) == 0.0
    c = fw.FootContact()
    on, off = P.IQ_CONTACT_ON_NM, P.IQ_CONTACT_OFF_NM
    assert not c.update(0.0, on - 0.01)
    assert c.update(0.0, on)                              # torque on
    assert c.update(0.0, off)                             # held down to the off threshold
    assert not c.update(0.0, off - 0.01)
    assert c.update(P.FSR_CONTACT_ON_COUNTS, 0.0)         # FSR on
    assert c.update(P.FSR_CONTACT_OFF_COUNTS, 0.0)
    assert not c.update(P.FSR_CONTACT_OFF_COUNTS - 1, 0.0)


def test_battery_and_imu_status_reach_the_app():
    from dog1_pi.link import EXT_BATTERY_KNOWN, STATUS_BATTERY_LOW, STATUS_IMU_STALE, Telemetry

    assert Telemetry(status=STATUS_BATTERY_LOW).to_json()["battery_low"] is True
    assert Telemetry(status=0, ext_flags=0).to_json()["battery_known"] is False
    assert Telemetry(status=0, ext_flags=EXT_BATTERY_KNOWN).to_json()["battery_known"] is True
    assert Telemetry(status=STATUS_IMU_STALE).to_json()["imu_ok"] is False
    assert Telemetry(status=0).to_json()["imu_ok"] is True
    src = (ROOT / "firmware" / "include" / "link.h").read_text()
    assert f"kStatusBatteryLow = 0x{STATUS_BATTERY_LOW:02X}" in src
    assert f"kStatusImuStale = 0x{STATUS_IMU_STALE:02X}" in src
    assert f"kExtBatteryKnown = 0x{EXT_BATTERY_KNOWN:02X}" in src
    assert "return od::requestVbus(node);" in (ROOT / "firmware" / "src" / "main.cpp").read_text()  # node 1: the pacer


def test_platformio_pins_exact_platform_and_library_versions():
    """Council R4 (OPUS-R4-10): platformio.ini must pin exact @x.y.z versions for the Teensy
    platform and every sensor library so fresh builds cannot silently drift."""
    import configparser

    cfg = configparser.ConfigParser()
    cfg.read(ROOT / "firmware" / "platformio.ini")
    env = cfg["env:teensy41"]
    exact_pin = re.compile(r"^[^^~<>*]+@\d+\.\d+\.\d+$")
    platform = env["platform"].strip()
    assert exact_pin.match(platform), f"platform is not pinned to an exact x.y.z version: {platform!r}"
    deps = [line.strip() for line in env["lib_deps"].splitlines() if line.strip()]
    assert deps, "expected non-empty lib_deps"
    for dep in deps:
        assert exact_pin.match(dep), f"lib_deps entry is not pinned to an exact x.y.z version: {dep!r}"


def test_usb_report_is_non_blocking_and_fits_in_one_slot(tmp_path):
    """Council R4 (OPUS-R4-2): loop() must never block on USB CDC TX (which stalls up to 121 ms
    past D38's 100 ms ODrive watchdog when the host stops reading). firmware/src/ must contain no
    blocking Serial.print/println calls, every USB Serial write must be guarded by both !Serial
    and availableForWrite() >= len, and the formatted report must fit in one 2048-byte USB slot."""
    import os
    import subprocess

    for src_file in sorted((ROOT / "firmware" / "src").glob("*.cpp")):
        text = src_file.read_text()
        assert not re.search(r"\bSerial\.print(?:ln)?\s*\(", text), (
            f"blocking USB Serial.print/println found in {src_file.name}"
        )
        assert not re.search(r"\bSerial\.write\s*\(", text), (
            f"unguarded direct Serial.write found in {src_file.name}; use writeUsbReportNonBlocking"
        )

    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    report_block = main_src.split("lastReport = nowMs;", 1)[1]
    assert "writeUsbReportNonBlocking(Serial," in report_block
    assert re.search(r"\breport\.can_rx_dropped\s*=\s*dog1::canhw::rxDropped\(\)\s*;", report_block), report_block
    assert re.search(r"\breport\.tof_errors\s*=\s*dog1::tofhw::errorCount\(\)\s*;", report_block), report_block
    assert re.search(r"\breport\.tof_bus_clears\s*=\s*dog1::tofhw::busClearCount\(\)\s*;", report_block), report_block

    usb_h = ROOT / "firmware" / "include" / "usb_report.h"
    usb_cpp = ROOT / "firmware" / "src" / "usb_report.cpp"
    assert usb_h.exists() and usb_cpp.exists(), "usb_report.{h,cpp} missing"
    h_text = usb_h.read_text()
    assert "if (!serial)" in h_text and "availableForWrite()" in h_text and "serial.write(" in h_text

    harness = tmp_path / "test_usb_report.cpp"
    harness.write_text(
        r"""
#include <cassert>
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "usb_report.h"

struct FakeSerial {
  bool connected = true;
  int avail = 2048;
  int write_calls = 0;
  std::vector<std::string> writes;

  explicit operator bool() const { return connected; }
  int availableForWrite() const { return avail; }
  size_t write(const uint8_t* buf, size_t len) {
    ++write_calls;
    writes.emplace_back(reinterpret_cast<const char*>(buf), len);
    return len;
  }
};

// Model of Teensy 4 cores/teensy4/usb_serial.c (TX_NUM=4, TX_SIZE=2048) where
// availableForWrite() sums non-busy slots excluding tx_head, and writing when tx_head is busy
// would spin for TX_TIMEOUT_MSEC = 120 ms.
struct Teensy4UsbStub {
  static constexpr uint32_t kTxNum = 4;
  static constexpr uint32_t kTxSize = 2048;
  bool connected = true;
  bool busy[kTxNum] = {false, false, false, false};
  uint32_t tx_head = 0;
  uint32_t stalled_calls = 0;
  uint32_t written_calls = 0;

  explicit operator bool() const { return connected; }

  int availableForWrite() const {
    uint32_t sum = 0;
    for (uint32_t i = 0; i < kTxNum; ++i) {
      if (i == tx_head) continue;
      if (!busy[i]) sum += kTxSize;
    }
    return static_cast<int>(sum);
  }

  size_t write(const uint8_t* /*buf*/, size_t len) {
    if (busy[tx_head]) {
      ++stalled_calls;  // Would have blocked loop() for 121 ms!
      return 0;
    }
    busy[tx_head] = true;
    tx_head = (tx_head + 1u) % kTxNum;
    ++written_calls;
    return len;
  }

  void hostDrainAll() {
    for (uint32_t i = 0; i < kTxNum; ++i) busy[i] = false;
  }
};

int main() {
  const dog1::UsbReport base{
      true, "idle", 0u, 0u, 0u, true, true, 0u, 0u, 0.1234f, 5u, {100u, 200u, 300u, 400u}, 0u,
  };
  char buf[dog1::kUsbReportBufSize];
  const size_t len = dog1::formatUsbReport(base, buf, sizeof(buf));
  assert(len > 0 && len < dog1::kUsbReportBufSize && len <= dog1::kUsbTxSlotBytes);
  const std::string line(buf, len);
  assert(line.find("dog1 self-test ok") != std::string::npos);
  assert(line.find(", mode idle") != std::string::npos);
  assert(line.find(", CAN rx dropped 0") != std::string::npos);
  assert(line.find(", tof errors 0, tof bus clears 0") != std::string::npos);
  assert(line.find(", follow peak 0.123 rad node 5") != std::string::npos);
  assert(line.find(", fsr 100 200 300 400") != std::string::npos);
  assert(line.size() >= 2 && line[line.size() - 2] == '\r' && line[line.size() - 1] == '\n');

  dog1::UsbReport with_tof = base;
  with_tof.tof_errors = 7u;
  with_tof.tof_bus_clears = 2u;
  const size_t tlen = dog1::formatUsbReport(with_tof, buf, sizeof(buf));
  assert(tlen > 0 && tlen < dog1::kUsbReportBufSize);
  assert(std::string(buf, tlen).find(", tof errors 7, tof bus clears 2") != std::string::npos);

  // Worst-case lengths (all max counters, extreme/non-finite floats) must stay well within 2048 B.
  const float peaks[] = {0.0f, -0.0001f, 0.9999f, FLT_MAX, -FLT_MAX, NAN, INFINITY, -INFINITY};
  for (float p : peaks) {
    const dog1::UsbReport worst{
        false, "holding", UINT32_MAX, UINT32_MAX, UINT32_MAX, false, false, UINT32_MAX, UINT32_MAX,
        p, UINT8_MAX, {UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX}, UINT32_MAX,
    };
    const size_t wlen = dog1::formatUsbReport(worst, buf, sizeof(buf));
    assert(wlen > 0 && wlen < dog1::kUsbReportBufSize && wlen <= dog1::kUsbTxSlotBytes);
    assert(buf[wlen - 2] == '\r' && buf[wlen - 1] == '\n');
  }

  // I-5 (U1): formatUsbReport() buf/buf_size < 2u boundary guards.
  assert(dog1::formatUsbReport(base, nullptr, 64u) == 0u);
  char tiny[2] = {'X', 'Y'};
  assert(dog1::formatUsbReport(base, tiny, 0u) == 0u && tiny[0] == 'X' && tiny[1] == 'Y');
  assert(dog1::formatUsbReport(base, tiny, 1u) == 0u && tiny[0] == 'X' && tiny[1] == 'Y');
  assert(dog1::formatUsbReport(base, tiny, 2u) == 1u && tiny[0] == 'd' && tiny[1] == '\0');

  // Case 1: !Serial (DTR low / host disconnected) -> skip cleanly, 0 writes.
  FakeSerial s;
  uint32_t dropped = 0;
  s.connected = false;
  s.avail = 4096;
  assert(!dog1::writeUsbReportNonBlocking(s, base, dropped));
  assert(s.write_calls == 0 && dropped == 1u);

  // Case 2: connected, availableForWrite() == 0 -> skip cleanly, 0 writes.
  s.connected = true;
  s.avail = 0;
  assert(!dog1::writeUsbReportNonBlocking(s, base, dropped));
  assert(s.write_calls == 0 && dropped == 2u);

  // Case 3: connected, availableForWrite() == len - 1 (one byte short) -> no partial write!
  s.avail = static_cast<int>(len - 1u);
  assert(!dog1::writeUsbReportNonBlocking(s, base, dropped));
  assert(s.write_calls == 0 && dropped == 3u);

  // Case 4: connected, availableForWrite() == len -> single complete write.
  s.avail = static_cast<int>(len);
  dog1::UsbReport with_drops = base;
  with_drops.usb_reports_dropped = dropped;
  assert(dog1::writeUsbReportNonBlocking(s, with_drops, dropped));
  assert(s.write_calls == 1 && dropped == 3u);
  assert(s.writes[0].find(", usb dropped 3\r\n") != std::string::npos);

  // Case 5: Teensy 4 4-slot queue simulation when host stops reading at t = 5 s for 10 s.
  Teensy4UsbStub t4;
  uint32_t t4_dropped = 0;
  for (int sec = 0; sec < 20; ++sec) {
    if (sec < 5 || sec >= 15) t4.hostDrainAll();
    dog1::UsbReport r = base;
    r.usb_reports_dropped = t4_dropped;
    dog1::writeUsbReportNonBlocking(t4, r, t4_dropped);
  }
  assert(t4.stalled_calls == 0u);  // Zero stalls over the entire 10 s host blackout!
  assert(t4_dropped > 0u);         // Reports during blackout were cleanly dropped, not blocked.
  assert(t4.written_calls >= 10u); // Normal reports before and after blackout were delivered.
  return 0;
}
"""
    )
    exe = tmp_path / "test_usb_report"
    cxx = os.environ.get("CXX", "c++")
    subprocess.run(
        [
            cxx,
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Wdouble-promotion",
            "-Werror",
            f"-I{ROOT / 'firmware' / 'include'}",
            str(usb_cpp),
            str(harness),
            "-o",
            str(exe),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True)


def test_gen_params_emits_calibrated_tof_range_max_and_enforces_mode_ceiling(tmp_path):
    """OPUS-R15-1: firmware/gen_params.py must emit P.TOF_RANGE_MAX_MM (not hardcode
    P.TOF_MODE_RANGE_MAX_MM[tof_mode]), enforce 0 < TOF_RANGE_MAX_MM <= mode ceiling,
    and --check must catch a mismatch between cad/parameters.py and dog1_params.h."""
    import importlib.util
    import types

    spec = importlib.util.spec_from_file_location("dog1_gen_params_r16", ROOT / "firmware" / "gen_params.py")
    gp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gp)

    # Clone P attributes so we can vary TOF_RANGE_MAX_MM without mutating cad.parameters.
    p_copy = types.SimpleNamespace(**{k: getattr(P, k) for k in dir(P) if not k.startswith("__")})
    p_copy.TOF_RANGE_MAX_MM = 1100.0
    rendered_1100 = gp.render(p_copy)
    assert "constexpr float TOF_RANGE_MAX_MM = 1100.0f;" in rendered_1100, rendered_1100

    # Verify --check catches mismatch when dog1_params.h has stale 1100.0f vs P's 1350.0f.
    fake_proj = tmp_path / "firmware"
    (fake_proj / "include").mkdir(parents=True)
    (fake_proj / "include" / "dog1_params.h").write_text(rendered_1100)
    assert gp.check(fake_proj) is False, "gen_params.check() failed to detect stale TOF_RANGE_MAX_MM"
    gp.generate(fake_proj)
    assert gp.check(fake_proj) is True

    # Out-of-ceiling, non-positive, non-finite, or bool values must raise ValueError.
    for bad in (1400.0, 0.0, -50.0, float("nan"), float("inf"), True):
        p_bad = types.SimpleNamespace(**{k: getattr(P, k) for k in dir(P) if not k.startswith("__")})
        p_bad.TOF_RANGE_MAX_MM = bad
        with pytest.raises(ValueError):
            gp.render(p_bad)


def test_r16_firmware_main_setup_loop_ordering_and_3d_tilt(tmp_path):
    """R16 firmware safety invariants in main.cpp:
    (1) setup() omits blocking Serial.begin(...) and expands Serial1 RX/TX rings >= 256 B before begin().
    (2) 1 kHz control tick calls pollImu(nowMs) BEFORE checkMotion(nowMs) and gSupervisor.update(nowMs).
    (3) CAN RX loop syncs gMode immediately (via syncMode) so onTurnLost cannot leave gMode desynced.
    (4) Mode::Fault calls canhw::abortTx() before estopAll(), and gClosedLoopPending gates on canhw::txIdle().
    (5) True 3D tilt acosf(cosf(roll)*cosf(pitch)) catches diagonal 33/33 deg (> 45 deg) and +/-inf -> NAN."""
    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()

    setup = main.split("void setup()", 1)[1].split("void loop()", 1)[0]
    setup_code = re.sub(r"//.*", "", setup)
    assert "Serial.begin(" not in setup_code, "blocking Serial.begin() must be removed from setup()"
    assert "Serial1.addMemoryForRead(" in setup and "Serial1.addMemoryForWrite(" in setup
    assert setup.index("Serial1.addMemoryForRead(") < setup.index("Serial1.begin(")
    assert setup.index("Serial1.addMemoryForWrite(") < setup.index("Serial1.begin(")
    rx_match = re.search(r"gLinkRxBuf\[(\d+)\]", main)
    tx_match = re.search(r"gLinkTxBuf\[(\d+)\]", main)
    assert rx_match and int(rx_match.group(1)) >= 256, "Serial1 RX buffer must be >= 256 B"
    assert tx_match and int(tx_match.group(1)) >= 256, "Serial1 TX buffer must be >= 256 B"

    loop = main.split("void loop()", 1)[1]
    can_rx_to_link = loop.split("handleFrame(f, nowMs);", 1)[1].split("readLink(nowMs);", 1)[0]
    assert "syncMode(nowMs);" in can_rx_to_link, "gMode must sync immediately after handleFrame() (onTurnLost)"

    ctrl = loop.split("if (nowUs - lastCtrl >= kCtrlPeriodUs)", 1)[1].split("if (nowMs - lastTof", 1)[0]
    assert ctrl.index("pollImu(nowMs);") < ctrl.index("checkMotion(nowMs);") < ctrl.index("gSupervisor.update(nowMs);"), ctrl

    fault_case = main.split("case Mode::Fault:", 1)[1].split("break;", 1)[0]
    assert "dog1::canhw::abortTx();" in fault_case
    assert fault_case.index("dog1::canhw::abortTx();") < fault_case.index("estopAll();")

    cl_block = loop.split("if (gClosedLoopPending", 1)[1].split("setAllAxes(od::kClosedLoop);", 1)[0]
    assert "dog1::canhw::txIdle()" in cl_block, "gClosedLoopPending must gate on canhw::txIdle()"

    check_motion = main.split("void checkMotion(", 1)[1].split("void pollTof(", 1)[0]
    assert "dog1::bodyTiltRad(imuFresh(now_ms), gRoll, gPitchUp)" in check_motion, check_motion
    # Verify real compiled host-library body_tilt_rad AND sim_server.body_tilt_rad parity across grid (OPUS-R16-3).
    import math
    from sim.sim_server import body_tilt_rad as sim_body_tilt_rad

    assert fw.body_tilt_rad(True, 0.0, 0.0) == pytest.approx(0.0, abs=1e-6)
    assert fw.body_tilt_rad(True, math.radians(33.0), math.radians(33.0)) > math.radians(P.TILT_FAULT_DEG)
    assert fw.body_tilt_rad(True, math.radians(32.0), math.radians(32.0)) < math.radians(P.TILT_FAULT_DEG)
    for fresh, r, p in (
        (False, 0.0, 0.0),
        (True, float("nan"), 0.0),
        (True, 0.0, float("nan")),
        (True, float("inf"), 0.0),
        (True, 0.0, float("-inf")),
    ):
        assert math.isnan(fw.body_tilt_rad(fresh, r, p)), (fresh, r, p)
    for rd in (-60, -33, -32, -15, 0, 15, 32, 33, 60):
        for pd in (-60, -33, -32, -15, 0, 15, 32, 33, 60):
            rr, pr = math.radians(rd), math.radians(pd)
            assert sim_body_tilt_rad(rr, pr) == pytest.approx(fw.body_tilt_rad(True, rr, pr), abs=1e-7), (rd, pd)

    # Compile & run the REAL firmware dog1::bodyTiltRad() against Supervisor (33/33 deg -> Tilt, 32/32 -> ok, +/-inf -> ImuStale).
    harness = tmp_path / "tilt_3d.cpp"
    harness.write_text(
        r"""#include <cmath>
#include <cstdio>
#include "dog1_params.h"
#include "safety.h"
#include "sensing.h"

static void feedAllHealthy(dog1::Supervisor& sup, uint32_t t, uint8_t state) {
  for (uint8_t n = 1; n <= dog1::kNodeCount; ++n) {
    sup.onHeartbeat(n, t, 0u, state);
    sup.onEncoder(n, t);
  }
}

int main() {
  constexpr float kDeg = 0.017453292519943295f;
  const float diag = dog1::bodyTiltRad(true, 33.0f * kDeg, 33.0f * kDeg);
  const float safe_diag = dog1::bodyTiltRad(true, 32.0f * kDeg, 32.0f * kDeg);
  if (!(diag > dog1::param::TILT_FAULT_DEG * kDeg)) {
    std::fprintf(stderr, "diag too low: %f\n", static_cast<double>(diag));
    return 1;
  }
  if (!(safe_diag < dog1::param::TILT_FAULT_DEG * kDeg)) {
    std::fprintf(stderr, "safe_diag too high: %f\n", static_cast<double>(safe_diag));
    return 7;
  }
  if (!std::isnan(dog1::bodyTiltRad(true, INFINITY, 0.0f))) return 2;
  if (!std::isnan(dog1::bodyTiltRad(true, 0.0f, -INFINITY))) return 3;
  if (!std::isnan(dog1::bodyTiltRad(false, 0.0f, 0.0f))) return 4;

  // Arm a Supervisor and verify diagonal 33/33 deg tilt trips FaultCode::Tilt within TILT_FAULT_MS.
  dog1::Supervisor sup(dog1::param::COMMAND_TIMEOUT_MS, dog1::param::DRIVER_FEEDBACK_TIMEOUT_MS);
  sup.setMotionLimits(dog1::param::TILT_FAULT_DEG * kDeg, dog1::param::TILT_FAULT_MS,
                      dog1::param::FOLLOW_ERROR_MAX_RAD, dog1::param::FOLLOW_ERROR_MS,
                      dog1::param::FOLLOW_ERROR_WINDOW_MS);
  sup.setArmPose(true, 0);
  uint32_t t = 100u;
  feedAllHealthy(sup, t, 1u);
  sup.onCommand(t, false, false);
  sup.onMotion(t, 0.0f, 0.0f, 0);
  sup.update(t);
  t += 20u;
  feedAllHealthy(sup, t, 1u);
  sup.onCommand(t, true, false);
  sup.onMotion(t, 0.0f, 0.0f, 0);
  if (sup.update(t) != dog1::Mode::Active) return 5;
  for (uint32_t dt = 20u; dt <= dog1::param::TILT_FAULT_MS + 40u; dt += 20u) {
    t += 20u;
    feedAllHealthy(sup, t, 8u);
    sup.onCommand(t, true, false);
    sup.onMotion(t, diag, 0.0f, 0);
    sup.update(t);
  }
  if (sup.mode() != dog1::Mode::Fault || sup.fault() != dog1::FaultCode::Tilt) return 6;
  return 0;
}
"""
    )
    exe = tmp_path / "tilt_3d"
    subprocess.run(
        [
            os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror",
            f"-I{ROOT / 'firmware' / 'include'}",
            str(ROOT / "firmware" / "src" / "safety.cpp"),
            str(ROOT / "firmware" / "src" / "sensing.cpp"),
            str(harness),
            "-o", str(exe),
        ],
        check=True,
    )
    subprocess.run([str(exe)], check=True)


def test_r16_m1_trot_planar_speed_cap_level_ground_grid_and_margin(tmp_path):
    """R16 M1 (deep-w3-dog1-joints-safety-opus): Gait::step must cap the combined planar speed
    norm hypot(vx, vy) <= GAIT_SPEED_MAX_MM_S (600 mm/s, scaled proportionally) instead of
    clamping vx and vy independently. Diagonal (600, 600, 1) and the full 845-command level-ground
    grid must pass with 0 IK failures, 0 limit rejections, and >= 0.80 deg worst facet margin."""
    # Verify (600, 600, 1) through the host firmware_lib (sim path) produces 0 step_targets rejections.
    for vx, vy, wz in ((600.0, 600.0, 1.0), (500.0, 600.0, 1.0), (-600.0, -600.0, -1.0), (1e6, -1e6, 1.0)):
        g = fw.Gait()
        targets = np.array([fw.ik(leg, fw.neutral(leg)) for leg in range(4)], dtype=float)
        # Converge filtered speed to steady state, then sweep a full trot cycle at 1 ms ticks.
        for _ in range(25):
            g.step(0.5, vx, vy, wz, True)
        rejected = 0
        for _ in range(500):
            feet = g.step(0.001, vx, vy, wz, True)
            req = np.zeros((4, 3), dtype=float)
            have = []
            for leg in range(4):
                q = fw.ik(leg, feet[leg])
                assert q is not None and fw.allowed(leg, q), ((vx, vy, wz), leg, feet[leg])
                req[leg] = q
                have.append(True)
            targets, _, rej = fw.step_targets(targets, req, have, 0.001, settling=False)
            rejected += rej
        assert rejected == 0, ((vx, vy, wz), rejected)

    # Full 845-command level-ground sweep (vx, vy in -600..600 step 100; wz in {-1, -0.5, 0, 0.5, 1})
    # at 1 ms ticks over a full steady-state cycle + overflow/proportionality checks in native C++.
    harness = tmp_path / "m1_grid.cpp"
    harness.write_text(
        r"""#include <cfloat>
#include <cmath>
#include <cstdio>
#include "dog1_params.h"
#include "gait.h"
#include "joints.h"
#include "kinematics.h"

static float minFacetMarginDeg(dog1::Leg leg, const dog1::LegJoints& q) {
  constexpr float kDeg = 0.017453292519943295f;
  const float ab = q.abad / kDeg;
  const float qa = q.a / kDeg;
  const float qb = q.b / kDeg;
  const float spread = 2.0f * dog1::param::ZERO_HALF_DEG + qa - qb;
  const float dir = 0.5f * (qa + qb);
  float m = dog1::param::ABAD_RANGE_DEG - fabsf(ab);
  m = fminf(m, dog1::param::JOINT_A_RANGE_DEG - fabsf(qa));
  m = fminf(m, dog1::param::JOINT_B_RANGE_DEG - fabsf(qb));
  m = fminf(m, spread - dog1::param::JOINT_SPREAD_MIN_DEG);
  m = fminf(m, dog1::param::JOINT_SPREAD_MAX_DEG - spread);
  m = fminf(m, dog1::param::LEG_DIRECTION_MAX_DEG - fabsf(dir));
  if (dog1::legIsFront(leg)) {
    m = fminf(m, dir + dog1::param::LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG);
  } else {
    m = fminf(m, dog1::param::LEG_DIRECTION_TOWARD_CENTRE_MAX_DEG - dir);
  }
  return m;
}

int main() {
  const float wzs[] = {-1.0f, -0.5f, 0.0f, 0.5f, 1.0f};
  int cmds = 0;
  int ik_fail = 0;
  int limit_fail = 0;
  float worst_margin = 1e9f;
  for (int ivx = -600; ivx <= 600; ivx += 100) {
    for (int ivy = -600; ivy <= 600; ivy += 100) {
      for (float wz : wzs) {
        ++cmds;
        dog1::Gait g;
        dog1::Vec3 feet[dog1::kLegCount];
        const dog1::GaitCommand cmd{static_cast<float>(ivx), static_cast<float>(ivy), wz, true};
        for (int w = 0; w < 25; ++w) g.step(0.5f, cmd, 0.0f, 0.0f, feet);
        for (int t = 0; t < 500; ++t) {
          g.step(0.001f, cmd, 0.0f, 0.0f, feet);
          for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
            const dog1::Leg leg = static_cast<dog1::Leg>(l);
            dog1::LegJoints q{};
            if (!dog1::inverseKinematics(leg, feet[l], q)) {
              ++ik_fail;
              continue;
            }
            const float m = minFacetMarginDeg(leg, q);
            if (m < worst_margin) worst_margin = m;
            if (!dog1::jointPoseAllowed(leg, q)) ++limit_fail;
          }
        }
      }
    }
  }
  if (cmds != 845) {
    std::fprintf(stderr, "expected 845 commands, ran %d\n", cmds);
    return 1;
  }
  if (ik_fail != 0 || limit_fail != 0) {
    std::fprintf(stderr, "ik_fail=%d limit_fail=%d worst_margin=%.4f deg\n",
                 ik_fail, limit_fail, static_cast<double>(worst_margin));
    return 2;
  }
  if (!(worst_margin >= 0.80f)) {
    std::fprintf(stderr, "worst_margin %.4f deg < 0.80 deg\n", static_cast<double>(worst_margin));
    return 3;
  }

  // Proportionality & huge-finite-input safety (FLT_MAX must scale onto vmax circle without NaN/inf).
  dog1::Gait gHuge, gDiag;
  dog1::Vec3 fHuge[dog1::kLegCount], fDiag[dog1::kLegCount];
  for (int w = 0; w < 25; ++w) {
    gHuge.step(0.5f, {FLT_MAX, -FLT_MAX, 0.0f, true}, 0.0f, 0.0f, fHuge);
    gDiag.step(0.5f, {600.0f, -600.0f, 0.0f, true}, 0.0f, 0.0f, fDiag);
  }
  gHuge.step(0.001f, {FLT_MAX, -FLT_MAX, 0.0f, true}, 0.0f, 0.0f, fHuge);
  gDiag.step(0.001f, {600.0f, -600.0f, 0.0f, true}, 0.0f, 0.0f, fDiag);
  for (uint8_t l = 0; l < dog1::kLegCount; ++l) {
    if (!std::isfinite(fHuge[l].x) || !std::isfinite(fHuge[l].y) || !std::isfinite(fHuge[l].z)) return 4;
    if (fabsf(fHuge[l].x - fDiag[l].x) > 1e-3f || fabsf(fHuge[l].y - fDiag[l].y) > 1e-3f) return 5;
  }
  std::printf("OK %d %.4f\n", cmds, static_cast<double>(worst_margin));
  return 0;
}
"""
    )
    exe = tmp_path / "m1_grid"
    subprocess.run(
        [
            os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror",
            f"-I{ROOT / 'firmware' / 'include'}",
            str(ROOT / "firmware" / "src" / "gait.cpp"),
            str(ROOT / "firmware" / "src" / "kinematics.cpp"),
            str(harness),
            "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
    assert res.stdout.startswith("OK 845 "), res.stdout


def test_r16_m2_can_rx_arrival_timestamp_prevents_false_turn_lost_and_keeps_bus_cut(tmp_path):
    """R16 M2 (deep-w3-dog1-joints-safety-opus): can_hw::onRx must stamp millis() arrival time into
    odrive::Frame::rx_ms, clampRxMs must clamp future timestamps safely across uint32 wrap so rxMs
    is never ahead of nowMs, and main.cpp::handleFrame must pass rxMs to D51 DriverJoint and
    Supervisor so a >=200 ms loop() stall never triggers false TurnLost while a genuine bus cut or
    driver restart still latches TurnLost."""
    main = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    hf = main.split("void handleFrame(", 1)[1].split("void readLink(", 1)[0]
    assert "dog1::canhw::clampRxMs(f.rx_ms, now_ms)" in hf, hf
    assert "gSupervisor.onHeartbeat(node, rx_ms, err, state);" in hf, hf
    assert "gJoint[indexOf(node)].onHeartbeat(err, rx_ms)" in hf, hf
    assert "gJoint[indexOf(node)].onReading(pos, vel, rx_ms)" in hf, hf
    assert "gSupervisor.onEncoder(node, rx_ms);" in hf, hf
    assert "gBattery.onReading(vbus, rx_ms)" in hf, hf
    assert "gBattery.applyTelemetry(now_ms, status, t.ext_flags)" in main, (
        "sendTelemetry must route battery status through host-tested BatteryMonitor::applyTelemetry"
    )

    inc = tmp_path / "inc"
    inc.mkdir()
    (inc / "Arduino.h").write_text(
        r"""#pragma once
#include <stdint.h>
uint32_t millis();
"""
    )
    (inc / "imxrt_flexcan.h").write_text(
        r"""#pragma once
#include <stdint.h>
#define CAN3 0x401D8000u
#define IRQ_CAN3 154
#define FLEXCAN_MCR_AEN     (0x00001000u)
#define FLEXCAN_MCR_FRZ_ACK (0x01000000u)
#define FLEXCAN_MCR_HALT    (0x10000000u)
#define FLEXCAN_MCR_FRZ     (0x40000000u)
#define FLEXCAN_CTRL2_MRP   (1UL << 18)
#define FLEXCAN_IFLAG1_BUF7I (0x00000080u)
#define FLEXCAN_MB_CODE_RX_EMPTY    (4u)
#define FLEXCAN_MB_CODE_RX_FULL     (2u)
#define FLEXCAN_MB_CODE_RX_OVERRUN  (6u)
#define FLEXCAN_MB_CODE_TX_INACTIVE (8u)
#define FLEXCAN_MB_CODE_TX_ABORT    (9u)
#define FLEXCAN_MB_CODE_TX_ONCE     (0x0Cu)
#define FLEXCAN_MB_CS_CODE(x)       (((uint32_t)(x) & 0x0Fu) << 24)
#define FLEXCAN_MB_CS_CODE_MASK     (0x0F000000u)
#define FLEXCAN_get_code(cs)        (((cs) & FLEXCAN_MB_CS_CODE_MASK) >> 24)
namespace m2_spy {
struct FakeMcr {
  uint32_t val = 15u;
  operator uint32_t() const { return val; }
  FakeMcr& operator|=(uint32_t m) {
    val |= m;
    if ((val & (FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT)) == (FLEXCAN_MCR_FRZ | FLEXCAN_MCR_HALT)) val |= FLEXCAN_MCR_FRZ_ACK;
    return *this;
  }
  FakeMcr& operator&=(uint32_t m) {
    val &= m;
    if ((val & FLEXCAN_MCR_HALT) == 0u) val &= ~FLEXCAN_MCR_FRZ_ACK;
    return *this;
  }
};
extern FakeMcr gMcr;
extern uint32_t gCtrl2, gEsr1, gIflag1, gImask1, gTimer;
extern uint32_t gRximr[16], gMbCs[16], gMbId[16], gMbW0[16], gMbW1[16];
}
extern "C" void (*volatile _VectorsRam[200])(void);
#define NVIC_DISABLE_IRQ(irq) ((void)(irq))
#define NVIC_ENABLE_IRQ(irq)  ((void)(irq))
#define FLEXCANb_MCR(b)          (m2_spy::gMcr)
#define FLEXCANb_CTRL2(b)        (m2_spy::gCtrl2)
#define FLEXCANb_ESR1(b)         (m2_spy::gEsr1)
#define FLEXCANb_IFLAG1(b)       (m2_spy::gIflag1)
#define FLEXCANb_IMASK1(b)       (m2_spy::gImask1)
#define FLEXCANb_TIMER(b)        (m2_spy::gTimer)
#define FLEXCANb_RXIMR(b, n)     (m2_spy::gRximr[(n)])
#define FLEXCANb_MBn_CS(b, n)    (m2_spy::gMbCs[(n)])
#define FLEXCANb_MBn_ID(b, n)    (m2_spy::gMbId[(n)])
#define FLEXCANb_MBn_WORD0(b, n) (m2_spy::gMbW0[(n)])
#define FLEXCANb_MBn_WORD1(b, n) (m2_spy::gMbW1[(n)])
#define FLEXCANb_MAXMB_SIZE(b)   ((static_cast<uint32_t>(m2_spy::gMcr) & 0x7Fu) + 1u)
"""
    )
    (inc / "FlexCAN_T4.h").write_text(
        r"""#pragma once
#include <stdint.h>
#include "imxrt_flexcan.h"
enum FLEXCAN_RXQUEUE_TABLE { RX_SIZE_16 = 16, RX_SIZE_256 = 256 };
enum FLEXCAN_TXQUEUE_TABLE { TX_SIZE_2 = 2 };
enum FLEXCAN_MAILBOX { FIFO = 99 };
struct CAN_message_t {
  uint32_t id = 0;
  struct { bool extended = false; bool remote = false; } flags;
  uint8_t len = 8;
  uint8_t buf[8] = {0};
};
typedef void (*_MB_ptr)(const CAN_message_t&);
namespace m2_spy { extern _MB_ptr gRxHandler; }
template<uint32_t _bus, FLEXCAN_RXQUEUE_TABLE _rx, FLEXCAN_TXQUEUE_TABLE _tx>
class FlexCAN_T4 {
 public:
  void begin() {}
  void setBaudRate(uint32_t) {}
  void enableFIFO(bool = true) {}
  void enableFIFOInterrupt(bool = true) {}
  void onReceive(FLEXCAN_MAILBOX mb, _MB_ptr h) { if (mb == FIFO) m2_spy::gRxHandler = h; }
  int write(const CAN_message_t&) { return 1; }
};
"""
    )
    harness = tmp_path / "m2_rx_ts.cpp"
    harness.write_text(
        r"""#include <cstdio>
#include <cstring>
#include "Arduino.h"
#include "FlexCAN_T4.h"
#include "can_hw.h"
#include "dog1_params.h"
#include "joints.h"
#include "odrive_can.h"
#include "safety.h"

extern "C" void (*volatile _VectorsRam[200])(void) = {};

namespace m2_spy {
FakeMcr gMcr{};
uint32_t gCtrl2 = 0, gEsr1 = 0, gIflag1 = 0, gImask1 = 0, gTimer = 0;
uint32_t gRximr[16] = {}, gMbCs[16] = {}, gMbId[16] = {}, gMbW0[16] = {}, gMbW1[16] = {};
_MB_ptr gRxHandler = nullptr;
uint32_t gNowMs = 0;
}

uint32_t millis() { return m2_spy::gNowMs; }

static void injectHeartbeat(uint8_t node, uint32_t err, uint8_t state, uint32_t at_ms) {
  m2_spy::gNowMs = at_ms;
  CAN_message_t m{};
  m.id = dog1::odrive::arbitrationId(node, dog1::odrive::kHeartbeat);
  m.len = 8;
  std::memcpy(m.buf, &err, 4);
  m.buf[4] = state;
  m2_spy::gRxHandler(m);
}

static void injectEncoder(uint8_t node, float pos, float vel, uint32_t at_ms) {
  m2_spy::gNowMs = at_ms;
  CAN_message_t m{};
  m.id = dog1::odrive::arbitrationId(node, dog1::odrive::kEncoderEstimates);
  m.len = 8;
  std::memcpy(m.buf, &pos, 4);
  std::memcpy(m.buf + 4, &vel, 4);
  m2_spy::gRxHandler(m);
}

#define CHECK(c, m) do { if (!(c)) { std::fprintf(stderr, "FAIL: %s\n", m); return 1; } } while (0)

int main() {
  dog1::canhw::begin(1000000u);
  CHECK(m2_spy::gRxHandler != nullptr, "onRx not installed");

  // (1) clampRxMs wrap-safe behavior across normal & uint32 wrap boundaries.
  CHECK(dog1::canhw::clampRxMs(1000u, 1000u) == 1000u, "equal timestamp unchanged");
  CHECK(dog1::canhw::clampRxMs(950u, 1000u) == 950u, "past timestamp preserved");
  CHECK(dog1::canhw::clampRxMs(1002u, 1000u) == 1000u, "future timestamp clamped to nowMs");
  CHECK(dog1::canhw::clampRxMs(0x00000001u, 0xFFFFFFFFu) == 0xFFFFFFFFu, "post-wrap future rxMs clamped to pre-wrap nowMs");
  CHECK(dog1::canhw::clampRxMs(0xFFFFFF00u, 0x00000064u) == 0xFFFFFF00u, "pre-wrap past rxMs preserved after wrap");

  // (2) 250 ms and 1200 ms loop() stalls (both normal and straddling uint32 wrap):
  // heartbeats arrive on time inside onRx (first pre-watchdog err=0, then err=0x800) and are
  // drained after the stall. Arrival-time stamping must prevent false TurnLost!
  const uint32_t bases[] = {1000u, 0xFFFFFF60u};
  for (uint32_t base : bases) {
    dog1::DriverJoint dj;
    dog1::DriverJoint djNaive;  // contrast: processing-time stamping fails with false TurnLost!
    injectEncoder(1, 0.0f, 0.0f, base);
    injectHeartbeat(1, 0u, 1u, base);
    dog1::odrive::Frame f{};
    while (dog1::canhw::read(f)) {
      const uint32_t rx = dog1::canhw::clampRxMs(f.rx_ms, base);
      uint32_t err = 0; uint8_t st = 0; float pos = 0.0f, vel = 0.0f;
      if (dog1::odrive::parseHeartbeat(f, err, st)) {
        CHECK(dj.onHeartbeat(err, rx), "init hb");
        CHECK(djNaive.onHeartbeat(err, base), "init naive hb");
      } else if (dog1::odrive::parseEncoder(f, pos, vel)) {
        CHECK(dj.onReading(pos, vel, rx), "init enc");
        CHECK(djNaive.onReading(pos, vel, base), "init naive enc");
      }
    }

    // Stall loop() for 300 ms while driver keeps sending 10 Hz heartbeats:
    // t+50 (before 100 ms watchdog -> err=0), t+150 (watchdog expired -> 0x800), t+250 (0x800).
    injectHeartbeat(1, 0u, 1u, base + 50u);
    injectHeartbeat(1, 0x800u, 1u, base + 150u);
    injectHeartbeat(1, 0x800u, 1u, base + 250u);
    // Also inject a frame arriving 1 ms AFTER loop() sampled nowMs (must clamp to nowMs).
    const uint32_t drainNow = base + 300u;
    injectEncoder(1, 0.0f, 0.0f, drainNow + 1u);

    int drained = 0;
    while (dog1::canhw::read(f)) {
      ++drained;
      const uint32_t rx = dog1::canhw::clampRxMs(f.rx_ms, drainNow);
      CHECK(static_cast<int32_t>(rx - drainNow) <= 0, "clamped rxMs must never exceed drainNow");
      uint32_t err = 0; uint8_t st = 0; float pos = 0.0f, vel = 0.0f;
      if (dog1::odrive::parseHeartbeat(f, err, st)) {
        CHECK(dj.onHeartbeat(err, rx), "arrival-stamped delayed drain must NOT trigger false TurnLost");
        (void)djNaive.onHeartbeat(err, drainNow);
      } else if (dog1::odrive::parseEncoder(f, pos, vel)) {
        CHECK(dj.onReading(pos, vel, rx), "arrival-stamped encoder must stay valid");
        (void)djNaive.onReading(pos, vel, drainNow);
      }
    }
    CHECK(drained == 4, "expected 4 queued frames");
    CHECK(!dj.turnLost(), "DriverJoint must not lose turn on 300 ms loop() stall");
    CHECK(dj.fresh(drainNow), "clamped future encoder must be fresh at drainNow (no uint32 wrap underflow)");
    CHECK(djNaive.turnLost(), "control check: processing-time stamping WOULD have falsely tripped TurnLost");

    // Extend to a 1200 ms stall (> DRIVER_RESTART_GAP_MS) with continuous 10 Hz heartbeats: still 0 false TurnLost.
    for (uint32_t off = 350u; off <= 1450u; off += 100u) {
      injectHeartbeat(1, 0x800u, 1u, base + off);
    }
    const uint32_t drainLong = base + 1500u;
    while (dog1::canhw::read(f)) {
      const uint32_t rx = dog1::canhw::clampRxMs(f.rx_ms, drainLong);
      uint32_t err = 0; uint8_t st = 0;
      if (dog1::odrive::parseHeartbeat(f, err, st)) {
        CHECK(dj.onHeartbeat(err, rx), "1200 ms stall with 100 ms heartbeats must NOT trigger false TurnLost");
      }
    }
    CHECK(!dj.turnLost(), "long loop stall must preserve turn");
  }

  // (3) Genuine bus cuts / driver restarts MUST still trigger TurnLost!
  // (3a) 250 ms silence + heartbeat with err=0 (driver restarted without watchdog bit).
  {
    dog1::DriverJoint dj;
    injectEncoder(1, 0.0f, 0.0f, 5000u);
    injectHeartbeat(1, 0u, 1u, 5000u);
    dog1::odrive::Frame f{};
    while (dog1::canhw::read(f)) {
      uint32_t err = 0; uint8_t st = 0; float pos = 0.0f, vel = 0.0f;
      if (dog1::odrive::parseHeartbeat(f, err, st)) CHECK(dj.onHeartbeat(err, dog1::canhw::clampRxMs(f.rx_ms, 5000u)), "3a init hb");
      if (dog1::odrive::parseEncoder(f, pos, vel)) CHECK(dj.onReading(pos, vel, dog1::canhw::clampRxMs(f.rx_ms, 5000u)), "3a init enc");
    }
    injectHeartbeat(1, 0u, 1u, 5250u);  // genuine 250 ms bus cut, no 0x800 watchdog bit
    CHECK(dog1::canhw::read(f), "3a post-cut hb");
    uint32_t err = 0; uint8_t st = 0;
    CHECK(dog1::odrive::parseHeartbeat(f, err, st), "3a parse");
    CHECK(!dj.onHeartbeat(err, dog1::canhw::clampRxMs(f.rx_ms, 5250u)), "250 ms silence without 0x800 must trip TurnLost");
    CHECK(dj.turnLost(), "3a turnLost must be latched");
  }
  // (3b) 1200 ms silence + heartbeat WITH err=0x800 (driver rebooted and re-latched watchdog).
  {
    dog1::DriverJoint dj;
    injectEncoder(1, 0.0f, 0.0f, 8000u);
    injectHeartbeat(1, 0u, 1u, 8000u);
    dog1::odrive::Frame f{};
    while (dog1::canhw::read(f)) {
      uint32_t err = 0; uint8_t st = 0; float pos = 0.0f, vel = 0.0f;
      if (dog1::odrive::parseHeartbeat(f, err, st)) CHECK(dj.onHeartbeat(err, dog1::canhw::clampRxMs(f.rx_ms, 8000u)), "3b init hb");
      if (dog1::odrive::parseEncoder(f, pos, vel)) CHECK(dj.onReading(pos, vel, dog1::canhw::clampRxMs(f.rx_ms, 8000u)), "3b init enc");
    }
    injectHeartbeat(1, 0x800u, 1u, 9200u);  // genuine 1200 ms gap >= DRIVER_RESTART_GAP_MS
    CHECK(dog1::canhw::read(f), "3b post-cut hb");
    uint32_t err = 0; uint8_t st = 0;
    CHECK(dog1::odrive::parseHeartbeat(f, err, st), "3b parse");
    CHECK(!dj.onHeartbeat(err, dog1::canhw::clampRxMs(f.rx_ms, 9200u)), "1200 ms silence even with 0x800 must trip TurnLost");
    CHECK(dj.turnLost(), "3b turnLost must be latched");
  }

  // (4) Pre-clear queued heartbeat (rx_ms < clear_ms_) must NOT underflow awaiting_clear_ in Supervisor!
  {
    dog1::Supervisor sup(dog1::param::COMMAND_TIMEOUT_MS, dog1::param::DRIVER_FEEDBACK_TIMEOUT_MS);
    for (uint8_t n = 1; n <= dog1::kNodeCount; ++n) {
      sup.onHeartbeat(n, 100u, 0u, 8u);
      sup.onEncoder(n, 100u);
    }
    sup.onCommand(100u, false, false);
    sup.update(100u);
    sup.onCommand(110u, true, false);
    CHECK(sup.update(110u) == dog1::Mode::Active, "4 arm");
    sup.onHeartbeat(1, 120u, 1u, 1u);
    CHECK(sup.update(120u) == dog1::Mode::Fault, "4 fault");
    for (uint8_t n = 1; n <= dog1::kNodeCount; ++n) {
      sup.onHeartbeat(n, 150u, 0x4000u, 1u);
      sup.onEncoder(n, 150u);
    }
    sup.onCommand(150u, false, false);
    sup.requestClearFault(150u);
    CHECK(sup.update(150u) == dog1::Mode::Idle, "4 clear -> Idle at clear_ms_=150");
    // A heartbeat that arrived at rx_ms=149 (1 ms BEFORE clear_ms_=150) is drained at t=151:
    // must NOT underflow (149 - 150) to clear awaiting_clear_ and latch stale 0x4000 as post-clear!
    sup.onHeartbeat(1, 149u, 0x4000u, 1u);
    for (uint8_t n = 1; n <= dog1::kNodeCount; ++n) sup.onEncoder(n, 151u);
    sup.onCommand(151u, true, false);
    CHECK(sup.update(151u) == dog1::Mode::Idle, "pre-clear rx_ms=149 must not fault arm with stale 0x4000");
    // Once real post-clear error-free heartbeats arrive at t=170 (>= clear_ms_ + 15), arm succeeds.
    for (uint8_t n = 1; n <= dog1::kNodeCount; ++n) {
      sup.onHeartbeat(n, 170u, 0u, 1u);
      sup.onEncoder(n, 170u);
    }
    CHECK(sup.update(170u) == dog1::Mode::Active, "post-clear clean heartbeats arm cleanly");
  }

  std::printf("OK\n");
  return 0;
}
"""
    )
    exe = tmp_path / "m2_rx_ts"
    subprocess.run(
        [
            os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror",
            f"-I{inc}",
            f"-I{ROOT / 'firmware' / 'include'}",
            f"-I{ROOT / 'firmware' / 'lib' / 'can_hw' / 'src'}",
            str(ROOT / "firmware" / "lib" / "can_hw" / "src" / "can_hw.cpp"),
            str(ROOT / "firmware" / "src" / "odrive_can.cpp"),
            str(ROOT / "firmware" / "src" / "joints.cpp"),
            str(ROOT / "firmware" / "src" / "kinematics.cpp"),
            str(ROOT / "firmware" / "src" / "link.cpp"),
            str(ROOT / "firmware" / "src" / "safety.cpp"),
            str(harness),
            "-o", str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
    assert res.stdout.strip() == "OK", (res.stdout, res.stderr)


def test_supervisor_command_silence_relatches_rising_edges_in_idle_and_holding():
    """NEON-R24-2 / CARBON-R23-1: >= COMMAND_TIMEOUT_MS command silence in Idle or Holding
    (or Fault) must re-latch enable_ and resume_ high (matching boot) so a single returning
    enable=True (Idle) or enable=True, resume=True (Holding) packet after a UART/Wi-Fi outage
    can never arm or resume without a fresh false -> true edge within COMMAND_TIMEOUT_MS."""
    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def healthy(s, t, state=fw.AXIS_IDLE):
        for n in range(1, 13):
            s.heartbeat(n, t, 0, state)
            s.encoder(n, t)
        s.motion(t, 0.0, 0.0, 0)

    # (1) Idle: silence >= COMMAND_TIMEOUT_MS WITH periodic 10 ms update() ticks (realistic Teensy loop)
    s = fw.Supervisor(timeout, feedback)
    healthy(s, 0, fw.AXIS_IDLE)
    s.command(0, False, False)
    assert s.update(0) == 0
    for t in range(10, 2510, 10):
        healthy(s, t, fw.AXIS_IDLE)
        assert s.update(t) == 0
    # Returning lone enable=True (and repeated enable=True) must NOT arm!
    for dt in (0, 50, 100):
        t = 2510 + dt
        healthy(s, t, fw.AXIS_IDLE)
        s.command(t, True, False)
        assert s.update(t) == 0, f"NEON-R24-2: lone enable=True armed after Idle silence at t={t}"
    # Fresh false -> true within COMMAND_TIMEOUT_MS arms cleanly.
    healthy(s, 2650, fw.AXIS_IDLE)
    s.command(2650, False, False)
    assert s.update(2650) == 0
    healthy(s, 2660, fw.AXIS_IDLE)
    s.command(2660, True, False)
    assert s.update(2660) == 1

    # (2) Idle: exact COMMAND_TIMEOUT_MS boundary WITH ZERO intermediate update() calls
    # (verifies onCommand() captures was_fresh BEFORE updating last_command_ms_).
    s_no_upd = fw.Supervisor(timeout, feedback)
    healthy(s_no_upd, 0, fw.AXIS_IDLE)
    s_no_upd.command(0, False, False)
    assert s_no_upd.update(0) == 0
    healthy(s_no_upd, timeout, fw.AXIS_IDLE)
    s_no_upd.command(timeout, True, False)
    assert s_no_upd.update(timeout) == 0, "NEON-R24-2: onCommand() armed at exact COMMAND_TIMEOUT_MS without intermediate update()"
    # Control check: COMMAND_TIMEOUT_MS - 1 IS still fresh and arms normally.
    s_fresh = fw.Supervisor(timeout, feedback)
    healthy(s_fresh, 0, fw.AXIS_IDLE)
    s_fresh.command(0, False, False)
    assert s_fresh.update(0) == 0
    healthy(s_fresh, timeout - 1, fw.AXIS_IDLE)
    s_fresh.command(timeout - 1, True, False)
    assert s_fresh.update(timeout - 1) == 1

    # (3) Holding: after arming -> Holding, silence >= COMMAND_TIMEOUT_MS (both immediately on entry
    # and after observing {enable=True, resume=False} in Holding) must reject lone {enable=True, resume=True}
    # until a fresh resume: false -> true edge arrives within COMMAND_TIMEOUT_MS.
    def enter_holding(sup, t0=0):
        healthy(sup, t0, fw.AXIS_IDLE)
        sup.command(t0, False, False)
        assert sup.update(t0) == 0
        t = t0 + 10
        healthy(sup, t, fw.AXIS_IDLE)
        sup.command(t, True, False)
        assert sup.update(t) == 1
        for _ in range(timeout // 10 + 4):
            t += 10
            healthy(sup, t, fw.AXIS_CLOSED_LOOP)
            mode = sup.update(t)
        assert mode == 2
        return t

    # (3a) Holding silence WITH intermediate update() ticks after resume=False was previously seen.
    sh = fw.Supervisor(timeout, feedback)
    t = enter_holding(sh, 0)
    t += 10
    healthy(sh, t, fw.AXIS_CLOSED_LOOP)
    sh.command(t, True, False)  # sets resume_ = false in Holding
    assert sh.update(t) == 2
    for _ in range(timeout // 10 + 20):
        t += 10
        healthy(sh, t, fw.AXIS_CLOSED_LOOP)
        assert sh.update(t) == 2
    for dt in (0, 50, 100):
        healthy(sh, t + dt, fw.AXIS_CLOSED_LOOP)
        sh.command(t + dt, True, True)
        assert sh.update(t + dt) == 2, f"NEON-R24-2: lone resume=True left Holding after silence at dt={dt}"
    # Fresh resume: false -> true within COMMAND_TIMEOUT_MS leaves Holding -> Active cleanly.
    t += 150
    healthy(sh, t, fw.AXIS_CLOSED_LOOP)
    sh.command(t, True, False)
    assert sh.update(t) == 2
    t += 10
    healthy(sh, t, fw.AXIS_CLOSED_LOOP)
    sh.command(t, True, True)
    assert sh.update(t) == 1

    # (3b) Holding silence WITHOUT intermediate update() ticks (exact COMMAND_TIMEOUT_MS boundary).
    sh2 = fw.Supervisor(timeout, feedback)
    t = enter_holding(sh2, 0)
    t += 10
    healthy(sh2, t, fw.AXIS_CLOSED_LOOP)
    sh2.command(t, True, False)
    assert sh2.update(t) == 2
    t_after = t + timeout
    healthy(sh2, t_after, fw.AXIS_CLOSED_LOOP)
    sh2.command(t_after, True, True)
    assert sh2.update(t_after) == 2, "NEON-R24-2: onCommand() resumed Holding at exact COMMAND_TIMEOUT_MS without intermediate update()"
    # Fresh resume: false -> true still resumes cleanly.
    sh2.command(t_after + 10, True, False)
    assert sh2.update(t_after + 10) == 2
    sh2.command(t_after + 20, True, True)
    assert sh2.update(t_after + 20) == 1

    # (3c) Immediately after Active -> Holding timeout, a lone {enable=True, resume=True} must stay Holding.
    sh3 = fw.Supervisor(timeout, feedback)
    t = enter_holding(sh3, 0)
    t += 10
    healthy(sh3, t, fw.AXIS_CLOSED_LOOP)
    sh3.command(t, True, True)
    assert sh3.update(t) == 2, "NEON-R24-2: lone resume=True right after entering Holding must stay Holding"

    # (4) OPUS-R51-5 (F17 / F17h): 2^32 ms rollover silence where the returning timestamp aliases
    # as fresh in onCommand() (mod 2^32 < COMMAND_TIMEOUT_MS). Intermediate update() ticks in Idle
    # (safety.cpp:222-226) and Holding (safety.cpp:302-306) are the sole guard that re-latches
    # enable_ / resume_ high across the wrap.
    wrap = 1 << 32
    stale_steps = (1, timeout - 1, timeout, timeout + 1, 1000, 1 << 31, wrap - 1)

    # (4a) Idle 2^32 + 100 ms silence: lone enable=True must NOT arm (kills F17).
    for offset in (100, 400):
        s_wrap_idle = fw.Supervisor(timeout, feedback)
        healthy(s_wrap_idle, 0, fw.AXIS_IDLE)
        s_wrap_idle.command(0, False, False)
        assert s_wrap_idle.update(0) == 0
        for dt in stale_steps:
            healthy(s_wrap_idle, dt, fw.AXIS_IDLE)
            assert s_wrap_idle.update(dt) == 0
        t_ret = wrap + offset
        healthy(s_wrap_idle, t_ret, fw.AXIS_IDLE)
        s_wrap_idle.command(t_ret, True, False)
        assert s_wrap_idle.update(t_ret) == 0, (
            f"OPUS-R51-5 (F17): lone enable=True armed after 2^32+{offset} ms Idle silence"
        )
        # Fresh false -> true within COMMAND_TIMEOUT_MS still arms cleanly after the wrap.
        healthy(s_wrap_idle, t_ret + 10, fw.AXIS_IDLE)
        s_wrap_idle.command(t_ret + 10, False, False)
        assert s_wrap_idle.update(t_ret + 10) == 0
        healthy(s_wrap_idle, t_ret + 20, fw.AXIS_IDLE)
        s_wrap_idle.command(t_ret + 20, True, False)
        assert s_wrap_idle.update(t_ret + 20) == 1

    # (4b) Holding 2^32 + 100 ms silence: lone {enable=True, resume=True} must NOT resume (kills F17h).
    for offset in (100, 400):
        s_wrap_hold = fw.Supervisor(timeout, feedback)
        t0 = enter_holding(s_wrap_hold, 0)
        t_low = t0 + 10
        healthy(s_wrap_hold, t_low, fw.AXIS_CLOSED_LOOP)
        s_wrap_hold.command(t_low, True, False)  # lowers resume_
        assert s_wrap_hold.update(t_low) == 2
        for dt in stale_steps:
            ti = t_low + dt
            healthy(s_wrap_hold, ti, fw.AXIS_CLOSED_LOOP)
            assert s_wrap_hold.update(ti) == 2
        t_ret = t_low + wrap + offset
        healthy(s_wrap_hold, t_ret, fw.AXIS_CLOSED_LOOP)
        s_wrap_hold.command(t_ret, True, True)
        assert s_wrap_hold.update(t_ret) == 2, (
            f"OPUS-R51-5 (F17h): lone resume=True left Holding after 2^32+{offset} ms silence"
        )
        # Fresh resume: false -> true still leaves Holding -> Active cleanly.
        healthy(s_wrap_hold, t_ret + 10, fw.AXIS_CLOSED_LOOP)
        s_wrap_hold.command(t_ret + 10, True, False)
        assert s_wrap_hold.update(t_ret + 10) == 2
        healthy(s_wrap_hold, t_ret + 20, fw.AXIS_CLOSED_LOOP)
        s_wrap_hold.command(t_ret + 20, True, True)
        assert s_wrap_hold.update(t_ret + 20) == 1

    # Control: a real fresh resume rising edge at +100 ms (no stale update) DOES resume Holding -> Active.
    s_ctrl_hold = fw.Supervisor(timeout, feedback)
    t0 = enter_holding(s_ctrl_hold, 0)
    t_low = t0 + 10
    healthy(s_ctrl_hold, t_low, fw.AXIS_CLOSED_LOOP)
    s_ctrl_hold.command(t_low, True, False)
    assert s_ctrl_hold.update(t_low) == 2
    healthy(s_ctrl_hold, t_low + 100, fw.AXIS_CLOSED_LOOP)
    s_ctrl_hold.command(t_low + 100, True, True)
    assert s_ctrl_hold.update(t_low + 100) == 1



def test_r27_supervisor_active_command_timeout_before_update_and_arm_pending():
    """Council R27 (NEON-R26-2 + OPUS-R26-1):
    (1) In Mode::Active, a returning enable=True command arriving at dt >= COMMAND_TIMEOUT_MS
        (300 ms and 1000 ms, plus uint32 wrap) BEFORE update() MUST latch command_timed_out_
        and transition Active -> Holding (requiring a fresh resume edge), never silently refreshing
        the watchdog!
    (2) An explicit enable=False Disarm arriving at dt == 300 ms or 1000 ms BEFORE update()
        (even after an enable=True in the same pass) MUST still transition straight to Mode::Idle.
    (3) Control check: dt == COMMAND_TIMEOUT_MS - 1 (299 ms) with enable=True stays Active.
    (4) Supervisor::armPending() is True while an Idle arm request is deferred waiting on
        post-clear driver heartbeats, and False once resolved or cancelled.
    (5) main.cpp decodes Sync without touching gSupervisor and promotes gAppliedCmdSeq/gAppliedSyncSeq
        only after gSupervisor.update(nowMs); syncMode(nowMs); with !gSupervisor.armPending()."""
    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def healthy(s, t, state=fw.AXIS_CLOSED_LOOP, err=0):
        for n in range(1, 13):
            s.heartbeat(n, t, err, state)
            s.encoder(n, t)
        s.motion(t, 0.0, 0.0, 0)

    def arm_active(base_t=100):
        s = fw.Supervisor(timeout, feedback)
        healthy(s, base_t, fw.AXIS_IDLE)
        s.command(base_t, False, False)
        assert s.update(base_t) == 0
        t1 = (base_t + 20) & 0xFFFFFFFF
        healthy(s, t1, fw.AXIS_IDLE)
        s.command(t1, True, False)
        assert s.update(t1) == 1
        healthy(s, t1, fw.AXIS_CLOSED_LOOP)
        assert s.update(t1) == 1
        return s, t1

    # (1) Active + enable=True at dt == 300 ms and dt == 1000 ms BEFORE update() -> Holding (2),
    #     and requires a fresh resume: false -> true edge to return to Active!
    for base_t in (100, (0xFFFFFFFF - 150)):
        for dt in (timeout, 1000):
            s, t_last = arm_active(base_t)
            t_ret = (t_last + dt) & 0xFFFFFFFF
            healthy(s, t_ret, fw.AXIS_CLOSED_LOOP)
            s.command(t_ret, True, False)
            assert s.update(t_ret) == 2, f"NEON-R26-2: Active->Holding bypassed at base={base_t}, dt={dt}"
            # Lone resume=True immediately after entering Holding must NOT leave Holding!
            t_next = (t_ret + 10) & 0xFFFFFFFF
            healthy(s, t_next, fw.AXIS_CLOSED_LOOP)
            s.command(t_next, True, True)
            assert s.update(t_next) == 2
            # Fresh resume: false -> true leaves Holding -> Active cleanly.
            t_f = (t_next + 10) & 0xFFFFFFFF
            healthy(s, t_f, fw.AXIS_CLOSED_LOOP)
            s.command(t_f, True, False)
            assert s.update(t_f) == 2
            t_r = (t_f + 10) & 0xFFFFFFFF
            healthy(s, t_r, fw.AXIS_CLOSED_LOOP)
            s.command(t_r, True, True)
            assert s.update(t_r) == 1

            # Same-pass enable=True followed by enable=True, resume=True before update() STILL enters Holding!
            s_burst, t_last_b = arm_active(base_t)
            t_ret_b = (t_last_b + dt) & 0xFFFFFFFF
            healthy(s_burst, t_ret_b, fw.AXIS_CLOSED_LOOP)
            s_burst.command(t_ret_b, True, False)
            s_burst.command(t_ret_b, True, True)
            assert s_burst.update(t_ret_b) == 2

    # (2) Active + explicit enable=False at dt == 300 ms and 1000 ms BEFORE update() -> Idle (0).
    for dt in (timeout, 1000):
        s, t_last = arm_active(100)
        t_ret = t_last + dt
        healthy(s, t_ret, fw.AXIS_CLOSED_LOOP)
        s.command(t_ret, False, False)
        assert s.update(t_ret) == 0, f"explicit Disarm at dt={dt} must enter Idle"

        # enable=True followed by explicit enable=False in the same pass before update() -> Idle (0).
        s2, t_last2 = arm_active(100)
        t_ret2 = t_last2 + dt
        healthy(s2, t_ret2, fw.AXIS_CLOSED_LOOP)
        s2.command(t_ret2, True, False)
        s2.command(t_ret2, False, False)
        assert s2.update(t_ret2) == 0

    # (3) Control check: dt == COMMAND_TIMEOUT_MS - 1 (299 ms) stays Active.
    s_ok, t_last = arm_active(100)
    t_fresh = t_last + timeout - 1
    healthy(s_ok, t_fresh, fw.AXIS_CLOSED_LOOP)
    s_ok.command(t_fresh, True, False)
    assert s_ok.update(t_fresh) == 1

    # (4) armPending() stays True while deferred after Fault clear until post-clear heartbeats arrive.
    s_p, t_p = arm_active(100)
    assert s_p.arm_pending() is False
    healthy(s_p, t_p + 10, fw.AXIS_IDLE, err=1)
    assert s_p.update(t_p + 10) == 3
    healthy(s_p, t_p + 30, fw.AXIS_IDLE, err=0x4000)
    s_p.command(t_p + 30, False, False)
    s_p.clear_fault(t_p + 30)
    assert s_p.update(t_p + 30) == 0
    s_p.command(t_p + 35, True, False)
    for n in range(1, 13):
        s_p.encoder(n, t_p + 35)
    assert s_p.update(t_p + 35) == 0
    assert s_p.arm_pending() is True, "arm request deferred on !heardSinceClear() must report armPending()"
    healthy(s_p, t_p + 60, fw.AXIS_IDLE, err=0)
    assert s_p.update(t_p + 60) == 1
    assert s_p.arm_pending() is False

    # (5) Pin main.cpp Sync side-effect-free wiring and post-update ack promotion.
    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    read_link = main_src.split("void readLink(", 1)[1].split("\n}\n", 1)[0]
    assert "lk::decodeSync(" in read_link
    sync_branch = re.sub(r"//.*", "", read_link.split("lk::decodeSync(", 1)[1])
    assert "gSupervisor" not in sync_branch and "gCmd" not in sync_branch, sync_branch
    ctrl_block = main_src.split("if (nowUs - lastCtrl >= kCtrlPeriodUs)", 1)[1].split("if (nowMs - lastTof", 1)[0]
    assert ctrl_block.index("gSupervisor.update(nowMs);") < ctrl_block.index("syncMode(nowMs);") < ctrl_block.index("if (!gSupervisor.armPending())"), ctrl_block


def test_r28_supervisor_disarm_latch_and_same_pass_bursts():
    """Council R28 (NEON-R27-4 + CARBON-R27-4):
    (1) Active + >= COMMAND_TIMEOUT_MS silence + same-pass [enable=False, enable=True] OR
        [enable=True, enable=False, enable=True] before update() -> Mode::Idle (0), NOT Active (1),
        and stays Idle on a trailing enable=True (requires a fresh false -> true edge in Idle).
    (2) Fresh Active (dt < COMMAND_TIMEOUT_MS) + same-pass [enable=False, enable=True] before update()
        -> Mode::Idle (0) for at least one tick (never swallows Disarm or skips D44 armPoseAllowed).
    (3) Mode::Holding with pose_ok=False + same-pass [enable=False, enable=True] (resume=False) ->
        Mode::Idle (0), NEVER Mode::Active (1) (Holding never honors arm_request_ or bypasses D44).
    (4) Mode::Holding + same-pass [enable=False, enable=True, resume=True] -> Mode::Idle (0)
        (explicit Disarm dominates trailing resume in the same pass)."""
    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def healthy(s, t, state=fw.AXIS_CLOSED_LOOP):
        for n in range(1, 13):
            s.heartbeat(n, t, 0, state)
            s.encoder(n, t)
        s.motion(t, 0.0, 0.0, 0)

    def arm_active(base_t=100):
        s = fw.Supervisor(timeout, feedback)
        healthy(s, base_t, fw.AXIS_IDLE)
        s.command(base_t, False, False)
        assert s.update(base_t) == 0
        t1 = (base_t + 20) & 0xFFFFFFFF
        healthy(s, t1, fw.AXIS_IDLE)
        s.command(t1, True, False)
        assert s.update(t1) == 1
        healthy(s, t1, fw.AXIS_CLOSED_LOOP)
        assert s.update(t1) == 1
        return s, t1

    # (1) NEON-R27-4 / CARBON-R27-4: >= COMMAND_TIMEOUT_MS silence in Active + same-pass bursts -> Idle (0)
    for base_t in (100, (0xFFFFFFFF - 150)):
        for dt in (timeout, 1000):
            # Case A: [enable=False, enable=True]
            s_a, t_last = arm_active(base_t)
            t_ret = (t_last + dt) & 0xFFFFFFFF
            healthy(s_a, t_ret, fw.AXIS_CLOSED_LOOP)
            s_a.command(t_ret, False, False)
            s_a.command(t_ret, True, False)
            assert s_a.update(t_ret) == 0, f"NEON-R27-4 Case A bypassed Idle at base={base_t}, dt={dt}"
            # Trailing enable=True on next tick must stay Idle (enable_ is still true, no rising edge)
            t_next = (t_ret + 10) & 0xFFFFFFFF
            healthy(s_a, t_next, fw.AXIS_IDLE)
            s_a.command(t_next, True, False)
            assert s_a.update(t_next) == 0, "trailing enable=True after same-pass disarm must stay Idle"

            # Case B: [enable=True, enable=False, enable=True]
            s_b, t_last_b = arm_active(base_t)
            t_ret_b = (t_last_b + dt) & 0xFFFFFFFF
            healthy(s_b, t_ret_b, fw.AXIS_CLOSED_LOOP)
            s_b.command(t_ret_b, True, False)
            s_b.command(t_ret_b, False, False)
            s_b.command(t_ret_b, True, False)
            assert s_b.update(t_ret_b) == 0, f"NEON-R27-4 Case B bypassed Idle at base={base_t}, dt={dt}"

    # (2) CARBON-R27-4: fresh Active + same-pass [enable=False, enable=True] -> Idle (0)
    s_fresh, t_last = arm_active(100)
    t_b = t_last + 20
    healthy(s_fresh, t_b, fw.AXIS_CLOSED_LOOP)
    s_fresh.command(t_b, False, False)
    s_fresh.command(t_b, True, False)
    assert s_fresh.update(t_b) == 0, "CARBON-R27-4: fresh Active [false, true] burst must visit Idle"
    # Even with pose_ok=False, subsequent enable=True stays Idle (no rising edge), and fresh false->true faults Pose (D44)!
    s_fresh.arm_pose(False, 1)
    healthy(s_fresh, t_b + 10, fw.AXIS_IDLE)
    s_fresh.command(t_b + 10, True, False)
    assert s_fresh.update(t_b + 10) == 0
    healthy(s_fresh, t_b + 20, fw.AXIS_IDLE)
    s_fresh.command(t_b + 20, False, False)
    assert s_fresh.update(t_b + 20) == 0
    healthy(s_fresh, t_b + 30, fw.AXIS_IDLE)
    s_fresh.command(t_b + 30, True, False)
    assert s_fresh.update(t_b + 30) == 3 and s_fresh.fault() == 3  # Fault::Pose (D44 enforced!)

    # (3) CARBON-R27-4: Holding with pose_ok=False + same-pass [enable=False, enable=True] (resume=False) -> Idle (0)
    s_h, t_h = arm_active(100)
    t_hold = t_h + timeout + 10
    healthy(s_h, t_hold, fw.AXIS_CLOSED_LOOP)
    assert s_h.update(t_hold) == 2  # Mode::Holding
    s_h.arm_pose(False, 1)
    t_hb = t_hold + 10
    healthy(s_h, t_hb, fw.AXIS_CLOSED_LOOP)
    s_h.command(t_hb, False, False)
    s_h.command(t_hb, True, False)
    assert s_h.update(t_hb) == 0, "CARBON-R27-4: Holding [false, true] burst must go Idle, never bypass resume/D44"

    # (4) Holding + same-pass [enable=False, enable=True, resume=True] -> Idle (0)
    s_h2, t_h2 = arm_active(100)
    t_hold2 = t_h2 + timeout + 10
    healthy(s_h2, t_hold2, fw.AXIS_CLOSED_LOOP)
    assert s_h2.update(t_hold2) == 2
    t_hb2 = t_hold2 + 10
    healthy(s_h2, t_hb2, fw.AXIS_CLOSED_LOOP)
    s_h2.command(t_hb2, True, False)
    s_h2.command(t_hb2, False, False)
    s_h2.command(t_hb2, True, True)
    assert s_h2.update(t_hb2) == 0, "explicit Disarm in Holding must dominate trailing resume in same pass"


def test_r40_fault_clear_requires_post_clear_enable_rising_edge_in_idle():
    """OPUS-R39-2(b) / D22: pins firmware/src/safety.cpp:45-46 + :331 (and :320).
    An enable rising edge read while still in Fault (before update() clears Fault to Idle)
    must NOT leave arm_request_ latched after the clear, and holding enable=True once every
    driver's post-clear heartbeat arrives must NEVER arm without a fresh False->True edge in Idle."""
    estop = 0x4000
    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def drivers(s, t, err=0):
        for n in range(1, 13):
            s.heartbeat(n, t, err)
            s.encoder(n, t)

    def enter_fault(stale_before_clear=False):
        s = fw.Supervisor(timeout, feedback)
        drivers(s, 0)
        s.command(0, False, False)
        s.command(10, True, False)
        assert s.update(10) == 1
        drivers(s, 20, err=1)
        assert s.update(20) == 3
        t_clear = 40 if not stale_before_clear else (20 + timeout + 20)
        drivers(s, t_clear - 10, err=estop)
        s.command(t_clear, False, False)
        s.clear_fault(t_clear)
        return s, t_clear

    for stale_before_clear in (False, True):
        s, t_clear = enter_fault(stale_before_clear=stale_before_clear)
        # Rising enable edge arrives in Fault BEFORE update() runs the Fault -> Idle clear.
        t1 = t_clear + 1
        s.command(t1, True, False)
        assert s.update(t1) == 0, "Fault clear tick must enter Idle"
        assert s.arm_pending() is False, (
            "OPUS-R39-2(b): enable rising edge read in Fault left arm_request_ latched after clear"
        )
        assert s.update(t1 + 1) == 0
        assert s.arm_pending() is False

        # Send clean post-clear heartbeats past kClearDrainMs with enable held high (NO new edge).
        for dt in (20, 40, 60, 80):
            t = t_clear + dt
            drivers(s, t, err=0)
            s.command(t, True, False)
            assert s.update(t) == 0, (
                f"OPUS-R39-2(b): robot armed at dt={dt} with no enable rising edge after Fault clear"
            )
            assert s.arm_pending() is False

        # Sanity check: a genuine fresh False -> True edge in Idle arms cleanly once drivers reported.
        t_low = t_clear + 90
        drivers(s, t_low, err=0)
        s.command(t_low, False, False)
        assert s.update(t_low) == 0
        t_rise = t_clear + 100
        drivers(s, t_rise, err=0)
        s.command(t_rise, True, False)
        assert s.update(t_rise) == 1
        assert s.arm_pending() is False


def test_r40_same_pass_final_disarm_cancels_idle_arm_and_holding_resume():
    """OPUS-R39-2(c): pins firmware/src/safety.cpp:39-41 + :228.
    (1) From Idle, a same-pass [enable=True, enable=False] burst before update() must cancel
        arm_request_ and stay Idle (never energizing for one tick despite the final Disarm).
    (2) From Idle right after Fault clear (before heardSinceClear()), the same burst leaves
        armPending() False and never arms when post-clear heartbeats arrive.
    (3) From Holding, a same-pass [resume=True, enable=False] final-Disarm burst immediately
        enters Idle (0) with armPending() False (never stays powered for a tick)."""
    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def healthy(s, t, axis_state=fw.AXIS_IDLE, err=0):
        for n in range(1, 13):
            s.heartbeat(n, t, err, axis_state)
            s.encoder(n, t)
        s.motion(t, 0.0, 0.0, 0)

    # (1) Idle same-pass [enable=True, enable=False] cancel (kills safety.cpp:39-41 + :228 pair).
    s = fw.Supervisor(timeout, feedback)
    healthy(s, 100, fw.AXIS_IDLE)
    s.command(100, False, False)
    assert s.update(100) == 0
    healthy(s, 120, fw.AXIS_IDLE)
    s.command(120, True, False)
    s.command(120, False, False)
    assert s.update(120) == 0, "OPUS-R39-2(c): same-pass [enable=True, enable=False] in Idle energized robot"
    assert s.arm_pending() is False
    healthy(s, 130, fw.AXIS_IDLE)
    s.command(130, False, False)
    assert s.update(130) == 0
    assert s.arm_pending() is False

    # (2) Post-Fault-clear Idle same-pass [enable=True, enable=False] before heardSinceClear().
    s_fc = fw.Supervisor(timeout, feedback)
    healthy(s_fc, 0, fw.AXIS_IDLE)
    s_fc.command(0, False, False)
    s_fc.command(10, True, False)
    assert s_fc.update(10) == 1
    healthy(s_fc, 20, fw.AXIS_IDLE, err=1)
    assert s_fc.update(20) == 3
    healthy(s_fc, 30, fw.AXIS_IDLE, err=0x4000)
    s_fc.command(40, False, False)
    s_fc.clear_fault(40)
    assert s_fc.update(40) == 0
    for n in range(1, 13):
        s_fc.encoder(n, 45)
    s_fc.command(45, True, False)
    s_fc.command(45, False, False)
    assert s_fc.update(45) == 0
    assert s_fc.arm_pending() is False
    healthy(s_fc, 90, fw.AXIS_IDLE, err=0)
    s_fc.command(90, False, False)
    assert s_fc.update(90) == 0
    assert s_fc.arm_pending() is False

    # (3) Holding same-pass final-Disarm bursts -> immediate Idle (0), never powered for one tick.
    for burst in (
        ((True, True), (False, False)),
        ((True, False), (True, True), (False, False)),
    ):
        s_h = fw.Supervisor(timeout, feedback)
        healthy(s_h, 100, fw.AXIS_IDLE)
        s_h.command(100, False, False)
        assert s_h.update(100) == 0
        healthy(s_h, 120, fw.AXIS_IDLE)
        s_h.command(120, True, False)
        assert s_h.update(120) == 1
        healthy(s_h, 120, fw.AXIS_CLOSED_LOOP)
        assert s_h.update(120) == 1
        t_hold = 120 + timeout + 10
        healthy(s_h, t_hold, fw.AXIS_CLOSED_LOOP)
        assert s_h.update(t_hold) == 2  # Mode::Holding
        t_d = t_hold + 10
        healthy(s_h, t_d, fw.AXIS_CLOSED_LOOP)
        for en, res in burst:
            s_h.command(t_d, en, res)
        assert s_h.update(t_d) == 0, f"OPUS-R39-2(c): Holding final-Disarm burst {burst} stayed powered"
        assert s_h.arm_pending() is False
        healthy(s_h, t_d + 10, fw.AXIS_IDLE)
        s_h.command(t_d + 10, False, False)
        assert s_h.update(t_d + 10) == 0


def test_r51_supervisor_feedback_timeout_exact_boundary():
    """Council R51 (Opus O1 / MF06): Supervisor::checkDrivers must fault with DriverSilent at exact
    DRIVER_FEEDBACK_TIMEOUT_MS (200 ms) while staying Active at DRIVER_FEEDBACK_TIMEOUT_MS - 1 (199 ms),
    independently for heartbeat silence (safety.cpp:120) and encoder silence (safety.cpp:121)."""
    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)

    def boot_active(s):
        for t, en in ((0, False), (10, True), (20, True)):
            for n in range(1, 13):
                s.heartbeat(n, t, 0)
                s.encoder(n, t)
            s.command(t, en)
            assert s.update(t) == (0 if not en else 1)
        assert s.closed_loop_confirmed() is True

    # (1) Heartbeat silence on node 1 while all encoders and nodes 2..12 heartbeats stay fresh.
    s_hb = fw.Supervisor(timeout, feedback)
    boot_active(s_hb)
    t_ok = 20 + feedback - 1
    s_hb.command(t_ok, True)
    for n in range(1, 13):
        s_hb.encoder(n, t_ok)
    for n in range(2, 13):
        s_hb.heartbeat(n, t_ok, 0)
    assert s_hb.update(t_ok) == 1, f"heartbeat age {feedback - 1} ms unexpectedly faulted"

    t_fault = 20 + feedback
    s_hb.command(t_fault, True)
    for n in range(1, 13):
        s_hb.encoder(n, t_fault)
    for n in range(2, 13):
        s_hb.heartbeat(n, t_fault, 0)
    assert s_hb.update(t_fault) == 3, f"heartbeat age {feedback} ms must fault DriverSilent"
    assert s_hb.fault() == 1 and s_hb.fault_node() == 1

    # (2) Encoder silence on node 12 while all heartbeats and nodes 1..11 encoders stay fresh.
    s_enc = fw.Supervisor(timeout, feedback)
    boot_active(s_enc)
    s_enc.command(t_ok, True)
    for n in range(1, 13):
        s_enc.heartbeat(n, t_ok, 0)
    for n in range(1, 12):
        s_enc.encoder(n, t_ok)
    assert s_enc.update(t_ok) == 1, f"encoder age {feedback - 1} ms unexpectedly faulted"

    s_enc.command(t_fault, True)
    for n in range(1, 13):
        s_enc.heartbeat(n, t_fault, 0)
    for n in range(1, 12):
        s_enc.encoder(n, t_fault)
    assert s_enc.update(t_fault) == 3, f"encoder age {feedback} ms must fault DriverSilent"
    assert s_enc.fault() == 1 and s_enc.fault_node() == 12


CPP_SLIP_TEST = r"""
#include <cstdio>
#include <cstring>
#include <vector>
#include "link.h"

using namespace dog1::link;

static bool check(bool cond, const char* msg) {
  if (!cond) {
    std::fprintf(stderr, "FAIL: %s\n", msg);
    return false;
  }
  return true;
}

static std::vector<uint8_t> encCmd(const Command& c) {
  uint8_t buf[128];
  const size_t n = encodeCommand(c, buf, sizeof buf);
  return std::vector<uint8_t>(buf, buf + n);
}

static std::vector<uint8_t> encSync(const Sync& s) {
  uint8_t buf[32];
  const size_t n = encodeSync(s, buf, sizeof buf);
  return std::vector<uint8_t>(buf, buf + n);
}

int main() {
  // (1) Valid Command, Sync, Telemetry round-trip through SlipDecoder (with 0xC0 / 0xDB escaped bytes).
  Command c_in{};
  c_in.seq = 0xC0;
  c_in.flags = static_cast<uint8_t>(kFlagEnable | kFlagResume);
  c_in.gait = GaitMode::Joint;
  c_in.vx_mm_s = static_cast<int16_t>(0xDBC0);
  c_in.vy_mm_s = -123;
  c_in.wz_mrad_s = 456;
  for (size_t i = 0; i < kJointCount; ++i) c_in.joint_mrad[i] = static_cast<int16_t>(i * 50 - 300);
  c_in.joint_mrad[0] = static_cast<int16_t>(0xC0DB);
  c_in.joint_mrad[1] = static_cast<int16_t>(0xDBDB);

  auto cmd_wire = encCmd(c_in);
  if (!check(cmd_wire.size() > 2 && cmd_wire.front() == kEnd && cmd_wire.back() == kEnd, "cmd framing")) return 1;
  SlipDecoder dec;
  int got_packets = 0;
  Command c_out{};
  for (uint8_t b : cmd_wire) {
    if (dec.feed(b)) {
      ++got_packets;
      if (!check(decodeCommand(dec.data(), dec.size(), c_out), "decodeCommand valid")) return 1;
    }
  }
  if (!check(got_packets == 1, "expected 1 command packet")) return 1;
  if (!check(c_out.seq == c_in.seq && c_out.flags == c_in.flags && c_out.gait == c_in.gait &&
             c_out.vx_mm_s == c_in.vx_mm_s && c_out.vy_mm_s == c_in.vy_mm_s &&
             c_out.wz_mrad_s == c_in.wz_mrad_s, "command fields match")) return 1;
  for (size_t i = 0; i < kJointCount; ++i) {
    if (!check(c_out.joint_mrad[i] == c_in.joint_mrad[i], "command joint matches")) return 1;
  }

  for (uint8_t sseq : {uint8_t{1}, uint8_t{0xC0}, uint8_t{0xDB}}) {
    auto sw = encSync(Sync{sseq});
    SlipDecoder sdec;
    int sgot = 0;
    Sync s_out{};
    for (uint8_t b : sw) {
      if (sdec.feed(b)) {
        ++sgot;
        if (!check(decodeSync(sdec.data(), sdec.size(), s_out), "decodeSync valid")) return 1;
      }
    }
    if (!check(sgot == 1 && s_out.seq == sseq, "sync round-trip")) return 1;
  }

  // (2) Abort trailer (ESC 0x00 END) at EVERY split offset 1..len-1 across 6 energizing/Sync frames
  //     (OPUS-R51-1 C1 / C5): zero frames emitted for the aborted prefix, ONLY trailing stop decodes.
  Command stop_cmd{};
  stop_cmd.seq = 2;
  stop_cmd.flags = 0;
  stop_cmd.gait = GaitMode::Stand;
  auto stop_wire = encCmd(stop_cmd);

  Command c_en{}; c_en.seq = 1; c_en.flags = kFlagEnable; c_en.gait = GaitMode::Trot; c_en.vx_mm_s = 500;
  Command c_res{}; c_res.seq = 1; c_res.flags = static_cast<uint8_t>(kFlagEnable | kFlagResume);
  Command c_clr{}; c_clr.seq = 1; c_clr.flags = kFlagClearFault;
  std::vector<std::vector<uint8_t>> abort_frames = {
      encCmd(c_en),
      encCmd(c_res),
      encCmd(c_clr),
      cmd_wire,
      encSync(Sync{1}),
      encSync(Sync{0xDB}),
  };
  for (const auto& frame : abort_frames) {
    for (size_t split = 1; split < frame.size(); ++split) {
      SlipDecoder d;
      int pre_packets = 0;
      for (size_t i = 0; i < split; ++i) {
        if (d.feed(frame[i])) ++pre_packets;
      }
      const uint8_t trailer[3] = {kEsc, 0x00, kEnd};
      for (uint8_t b : trailer) {
        if (d.feed(b)) ++pre_packets;
      }
      if (!check(pre_packets == 0, "abort trailer must not emit any frame")) return 1;

      int post_packets = 0;
      Command decoded{};
      for (uint8_t b : stop_wire) {
        if (d.feed(b)) {
          ++post_packets;
          if (!check(decodeCommand(d.data(), d.size(), decoded), "trailing stop decode")) return 1;
        }
      }
      if (!check(post_packets == 1 && decoded.seq == 2 && decoded.flags == 0, "only trailing stop accepted")) {
        return 1;
      }
    }
  }

  // (3) Invalid escape sequence inside frame rejected, clean recovery on next frame (kills C1 & C5).
  {
    SlipDecoder d;
    const uint8_t bad_esc[] = {kEnd, kEsc, 0x01, 0x02, kEnd};
    for (uint8_t b : bad_esc) {
      if (!check(!d.feed(b), "invalid escape frame must be rejected")) return 1;
    }
    int ok_after = 0;
    for (uint8_t b : stop_wire) {
      if (d.feed(b)) ++ok_after;
    }
    if (!check(ok_after == 1, "recovery after invalid escape")) return 1;
  }

  // (4) Dangling ESC immediately before END ([END, <valid payload+CRC>, ESC, END]) rejected
  //     (NEON-R51-2 M-FW-11 / OPUS-R51-1 C2), followed by clean recovery.
  {
    Command c7{};
    c7.seq = 7;
    c7.flags = kFlagEnable;
    c7.gait = GaitMode::Trot;
    c7.vx_mm_s = 120;
    auto w7 = encCmd(c7);
    std::vector<uint8_t> dangling(w7.begin(), w7.end() - 1);
    dangling.push_back(kEsc);
    dangling.push_back(kEnd);

    SlipDecoder d;
    for (uint8_t b : dangling) {
      if (!check(!d.feed(b), "dangling ESC before END must be rejected")) return 1;
    }
    if (!check(d.size() == 0, "dangling ESC leaves size 0")) return 1;

    const uint8_t short_dangling[] = {kEnd, 0x01, kEsc, kEnd};
    for (uint8_t b : short_dangling) {
      if (!check(!d.feed(b), "short dangling ESC rejected")) return 1;
    }

    int recovered = 0;
    Command dec_stop{};
    for (uint8_t b : stop_wire) {
      if (d.feed(b)) {
        ++recovered;
        if (!check(decodeCommand(d.data(), d.size(), dec_stop), "recovery after dangling ESC")) return 1;
      }
    }
    if (!check(recovered == 1 && dec_stop.seq == 2 && dec_stop.flags == 0, "clean recovery after dangling ESC")) {
      return 1;
    }
  }

  // (5) Oversize frame (kMaxPacket + 1 = 65 bytes) rejected vs exact kMaxPacket (64 bytes) accepted
  //     (OPUS-R51-1 C3), followed by clean recovery.
  {
    SlipDecoder d;
    if (!check(!d.feed(kEnd), "start exact max")) return 1;
    for (size_t i = 0; i < kMaxPacket; ++i) {
      if (!check(!d.feed(0x07), "mid exact max")) return 1;
    }
    if (!check(d.feed(kEnd) && d.size() == kMaxPacket, "exact kMaxPacket accepted")) return 1;

    if (!check(!d.feed(kEnd), "start over max")) return 1;
    for (size_t i = 0; i < kMaxPacket + 1; ++i) {
      if (!check(!d.feed(0x07), "mid over max")) return 1;
    }
    if (!check(!d.feed(kEnd) && d.size() == 0, "kMaxPacket + 1 must be rejected")) return 1;

    int recovered = 0;
    for (uint8_t b : stop_wire) {
      if (d.feed(b)) ++recovered;
    }
    if (!check(recovered == 1, "recovery after oversize frame")) return 1;
  }

  // (6) decodeCommand & decodeSync validation: out-of-range gait with valid CRC (kills C4),
  //     bad CRC, wrong type, and wrong/truncated length.
  {
    uint8_t raw[kCommandLen + 2] = {};
    raw[0] = kTypeCommand;
    raw[1] = 9;
    raw[2] = kFlagEnable;
    raw[3] = 3;  // out-of-range GaitMode (> Joint == 2)
    uint16_t crc = crc16(raw, kCommandLen);
    raw[kCommandLen] = static_cast<uint8_t>(crc & 0xFFu);
    raw[kCommandLen + 1] = static_cast<uint8_t>(crc >> 8);
    Command out{};
    if (!check(!decodeCommand(raw, sizeof raw, out), "gait=3 with valid CRC must be rejected")) return 1;

    raw[3] = 255;
    crc = crc16(raw, kCommandLen);
    raw[kCommandLen] = static_cast<uint8_t>(crc & 0xFFu);
    raw[kCommandLen + 1] = static_cast<uint8_t>(crc >> 8);
    if (!check(!decodeCommand(raw, sizeof raw, out), "gait=255 with valid CRC must be rejected")) return 1;

    // Valid gait=2 passes, then bit-flip in CRC, wrong type, and truncated/overlong lengths fail.
    raw[3] = static_cast<uint8_t>(GaitMode::Joint);
    crc = crc16(raw, kCommandLen);
    raw[kCommandLen] = static_cast<uint8_t>(crc & 0xFFu);
    raw[kCommandLen + 1] = static_cast<uint8_t>(crc >> 8);
    if (!check(decodeCommand(raw, sizeof raw, out), "valid gait=2 accepted")) return 1;

    raw[kCommandLen] ^= 0x01;
    if (!check(!decodeCommand(raw, sizeof raw, out), "bad CRC rejected")) return 1;
    raw[kCommandLen] ^= 0x01;

    if (!check(!decodeCommand(raw, kCommandLen + 1, out), "truncated command rejected")) return 1;
    if (!check(!decodeCommand(raw, 2, out), "2-byte command rejected")) return 1;
    if (!check(!decodeCommand(raw, 0, out), "0-byte command rejected")) return 1;

    Sync s_out{};
    if (!check(!decodeSync(raw, sizeof raw, s_out), "command rejected by decodeSync")) return 1;

    uint8_t sraw[kSyncLen + 2] = {kTypeSync, 4, 0, 0};
    uint16_t scrc = crc16(sraw, kSyncLen);
    sraw[kSyncLen] = static_cast<uint8_t>(scrc & 0xFFu);
    sraw[kSyncLen + 1] = static_cast<uint8_t>(scrc >> 8);
    if (!check(decodeSync(sraw, sizeof sraw, s_out) && s_out.seq == 4, "valid sync accepted")) return 1;
    if (!check(!decodeCommand(sraw, sizeof sraw, out), "sync rejected by decodeCommand")) return 1;
    sraw[kSyncLen] ^= 0x80;
    if (!check(!decodeSync(sraw, sizeof sraw, s_out), "bad sync CRC rejected")) return 1;
  }

  std::printf("OK\n");
  return 0;
}
"""


def test_r52_cpp_slip_decoder_and_command_validation(tmp_path):
    """Council R52 (NEON-R51-2 / OPUS-R51-1): directly compile and test the robot-side C++
    SlipDecoder::feed and decodeCommand/decodeSync against abort trailers at every split offset,
    invalid escapes, dangling ESC before END, oversize frames, out-of-range gait with valid CRC,
    bad CRC, wrong type, and truncated lengths."""
    src, exe = tmp_path / "slip_test.cpp", tmp_path / "slip_test"
    src.write_text(CPP_SLIP_TEST)
    subprocess.run(
        [
            os.environ.get("CXX", "c++"),
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            f"-I{ROOT / 'firmware' / 'include'}",
            str(src),
            str(ROOT / "firmware" / "src" / "link.cpp"),
            "-o",
            str(exe),
        ],
        check=True,
    )
    res = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
    assert res.stdout.strip() == "OK", (res.stdout, res.stderr)


def test_r52_exact_boundary_timing_predicates():
    """Council R52 (OPUS-R51-4 / NEON-R51-4b): pin exact (limit - 1) vs (limit) millisecond
    >= vs > boundaries across all remaining safety & joint timing predicates:
      (1) safety.cpp:63  onHeartbeat post-clear drain grace (kClearDrainMs = 15 ms)
      (2) safety.cpp:89  checkClosedLoop confirmation grace (DRIVER_FEEDBACK_TIMEOUT_MS = 200 ms)
      (3) safety.cpp:258 Active tilt & IMU-stale hold (TILT_FAULT_MS = 200 ms)
      (4) safety.cpp:289 Holding tilt & IMU-stale hold (TILT_FAULT_MS = 200 ms)
      (5) safety.cpp:260 Active following hold (FOLLOW_ERROR_MS = 100 ms)
      (6) safety.cpp:291 Holding following hold (FOLLOW_ERROR_MS = 100 ms)
      (7) joints.cpp:68  DriverJoint::heard silence doubt (DRIVER_FEEDBACK_TIMEOUT_MS = 200 ms)
      (8) joints.cpp:99  DriverJoint::onHeartbeat D51 turn-lost gap (DRIVER_RESTART_GAP_MS = 1000 ms)"""
    import math

    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)
    tilt_rad = math.radians(P.TILT_FAULT_DEG)
    tilt_ms = int(P.TILT_FAULT_MS)
    follow_rad = P.FOLLOW_ERROR_MAX_RAD
    follow_ms = int(P.FOLLOW_ERROR_MS)
    follow_win = int(P.FOLLOW_ERROR_WINDOW_MS)
    restart_gap = int(P.DRIVER_RESTART_GAP_MS)
    clear_drain_ms = 15  # Supervisor::kClearDrainMs (firmware/include/safety.h)

    def healthy_all(s, t, state=fw.AXIS_CLOSED_LOOP):
        for n in range(1, 13):
            s.heartbeat(n, t, 0, state)
            s.encoder(n, t)

    def boot_active_with_limits():
        s = fw.Supervisor(timeout, feedback)
        s.limits(tilt_rad, tilt_ms, follow_rad, follow_ms, follow_win)
        for t, en in ((0, False), (10, True), (20, True)):
            healthy_all(s, t, fw.AXIS_CLOSED_LOOP)
            s.command(t, en)
            s.motion(t, 0.0, 0.0, 0)
            assert s.update(t) == (0 if not en else 1)
        assert s.closed_loop_confirmed() is True
        return s, 20

    def boot_holding_with_limits():
        s, t = boot_active_with_limits()
        for step in range(1, timeout + 2):
            t += 1
            if step % 10 == 0:
                healthy_all(s, t, fw.AXIS_CLOSED_LOOP)
            s.motion(t, 0.0, 0.0, 0)
            mode = s.update(t)
        assert mode == 2, f"expected Holding, got {mode}"
        return s, t

    # (1) safety.cpp:63 — kClearDrainMs (14 ms stays awaiting_clear_, 15 ms drains and arms).
    s_clr = fw.Supervisor(timeout, feedback)
    healthy_all(s_clr, 0, fw.AXIS_IDLE)
    s_clr.command(0, False)
    assert s_clr.update(0) == 0
    s_clr.heartbeat(1, 10, 0x10, fw.AXIS_IDLE)  # driver error -> fault on arm attempt
    for n in range(2, 13):
        s_clr.heartbeat(n, 10, 0, fw.AXIS_IDLE)
    for n in range(1, 13):
        s_clr.encoder(n, 10)
    s_clr.command(10, True)
    assert s_clr.update(10) == 3 and s_clr.fault() == 2

    # Clear fault at t = 100 -> enters Idle with clear_ms_ = 100, awaiting_clear_ = true.
    healthy_all(s_clr, 100, fw.AXIS_IDLE)
    s_clr.clear_fault(100)
    assert s_clr.update(100) == 0
    s_clr.command(105, False)
    assert s_clr.update(105) == 0
    s_clr.command(110, True)
    assert s_clr.update(110) == 0 and s_clr.arm_pending() is True

    # At dt = clear_drain_ms - 1 (14 ms), heartbeats still fall in the drain window -> arm stays pending.
    t_before = 100 + clear_drain_ms - 1
    s_clr.heartbeat(1, t_before, 0x10, fw.AXIS_IDLE)  # stale pre-clear error still ignored inside drain window
    for n in range(2, 13):
        s_clr.heartbeat(n, t_before, 0, fw.AXIS_IDLE)
    for n in range(1, 13):
        s_clr.encoder(n, t_before)
    s_clr.command(t_before, True)
    assert s_clr.update(t_before) == 0 and s_clr.arm_pending() is True, (
        f"clear drain ended early at dt={clear_drain_ms - 1}"
    )

    # At exact dt = clear_drain_ms (15 ms), error-free heartbeats clear awaiting_clear_ and arm Active.
    t_at = 100 + clear_drain_ms
    healthy_all(s_clr, t_at, fw.AXIS_IDLE)
    s_clr.command(t_at, True)
    assert s_clr.update(t_at) == 1 and s_clr.arm_pending() is False, (
        f"M-FW-13: clear drain did not end at exact dt={clear_drain_ms}"
    )

    # (2) safety.cpp:89 — checkClosedLoop grace (199 ms stays Active, 200 ms faults DriverIdle).
    s_cl = fw.Supervisor(timeout, feedback)
    healthy_all(s_cl, 0, fw.AXIS_IDLE)
    s_cl.command(0, False)
    assert s_cl.update(0) == 0
    healthy_all(s_cl, 10, fw.AXIS_IDLE)
    s_cl.command(10, True)
    assert s_cl.update(10) == 1  # armed_ms_ = 10, closed_loop_seen_ all False
    assert s_cl.closed_loop_confirmed() is False

    # Keep encoders, commands, and nodes 2..12 fresh while node 1 stays AXIS_IDLE.
    for t_mid in (60, 110, 160):
        s_cl.heartbeat(1, t_mid, 0, fw.AXIS_IDLE)
        for n in range(2, 13):
            s_cl.heartbeat(n, t_mid, 0, fw.AXIS_CLOSED_LOOP)
        for n in range(1, 13):
            s_cl.encoder(n, t_mid)
        s_cl.command(t_mid, True)
        assert s_cl.update(t_mid) == 1

    t_cl_ok = 10 + feedback - 1
    s_cl.heartbeat(1, t_cl_ok, 0, fw.AXIS_IDLE)
    for n in range(2, 13):
        s_cl.heartbeat(n, t_cl_ok, 0, fw.AXIS_CLOSED_LOOP)
    for n in range(1, 13):
        s_cl.encoder(n, t_cl_ok)
    s_cl.command(t_cl_ok, True)
    assert s_cl.update(t_cl_ok) == 1 and s_cl.closed_loop_confirmed() is False, (
        f"closed-loop grace faulted early at dt={feedback - 1}"
    )

    t_cl_fault = 10 + feedback
    s_cl.heartbeat(1, t_cl_fault, 0, fw.AXIS_IDLE)
    for n in range(2, 13):
        s_cl.heartbeat(n, t_cl_fault, 0, fw.AXIS_CLOSED_LOOP)
    for n in range(1, 13):
        s_cl.encoder(n, t_cl_fault)
    s_cl.command(t_cl_fault, True)
    assert s_cl.update(t_cl_fault) == 3 and (s_cl.fault(), s_cl.fault_node()) == (7, 1), (
        f"M-FW-16: checkClosedLoop did not fault DriverIdle at exact dt={feedback}"
    )

    # (3) & (4) safety.cpp:258 (Active) and safety.cpp:289 (Holding) — exact TILT_FAULT_MS boundary
    #     for both finite tilt (code 4) and NaN IMU-stale tilt (code 8).
    for mode_name, expected_mode, boot_fn, send_cmd in (
        ("Active", 1, boot_active_with_limits, True),
        ("Holding", 2, boot_holding_with_limits, False),
    ):
        for tilt_val, exp_fault in ((tilt_rad + 0.05, 4), (float("nan"), 8)):
            sup, t0 = boot_fn()
            t_start = t0 + 1
            for dt in range(tilt_ms + 1):
                t = t_start + dt
                if dt % 10 == 0:
                    healthy_all(sup, t, fw.AXIS_CLOSED_LOOP)
                    if send_cmd:
                        sup.command(t, True)
                sup.motion(t, tilt_val, 0.0, 0)
                m = sup.update(t)
                if dt < tilt_ms:
                    assert m == expected_mode, f"{mode_name} tilt/imu faulted early at dt={dt}"
                else:
                    assert m == 3 and (sup.fault(), sup.fault_node()) == (exp_fault, 0), (
                        f"OPUS-R51-4: {mode_name} tilt/imu did not fault code {exp_fault} at exact dt={tilt_ms}: "
                        f"mode={m}, fault={sup.fault()}"
                    )

    # (5) & (6) safety.cpp:260 (Active) and safety.cpp:291 (Holding) — exact FOLLOW_ERROR_MS boundary.
    for mode_name, expected_mode, boot_fn, send_cmd in (
        ("Active", 1, boot_active_with_limits, True),
        ("Holding", 2, boot_holding_with_limits, False),
    ):
        sup, t0 = boot_fn()
        # First bad tick at t0 + 1 credits dt = 1 ms of followOverMs(), so tick k = follow_ms reaches exact limit.
        for k in range(1, follow_ms + 1):
            t = t0 + k
            if k % 10 == 0:
                healthy_all(sup, t, fw.AXIS_CLOSED_LOOP)
                if send_cmd:
                    sup.command(t, True)
            sup.motion(t, 0.0, follow_rad + 0.05, 6)
            m = sup.update(t)
            if k < follow_ms:
                assert m == expected_mode, f"{mode_name} following faulted early at k={k}"
            else:
                assert m == 3 and (sup.fault(), sup.fault_node()) == (5, 6), (
                    f"OPUS-R51-4: {mode_name} following did not fault at exact {follow_ms} ms: "
                    f"mode={m}, fault={sup.fault()}, node={sup.fault_node()}"
                )

    # (7) joints.cpp:68 — DriverJoint::heard silence doubt threshold (199 ms no doubt, 200 ms doubt).
    dj_ok = fw.DriverJoint(0.0, 1.0)
    assert dj_ok.heartbeat(0, 0) and dj_ok.reading(0.0, 0)
    assert dj_ok.reading(0.1, feedback - 1) is True
    assert dj_ok.kept() is True and dj_ok.fresh(feedback - 1) is True
    assert dj_ok.heartbeat(0, feedback - 1) is True and dj_ok.lost() is False

    dj_doubt = fw.DriverJoint(0.0, 1.0)
    assert dj_doubt.heartbeat(0, 0) and dj_doubt.reading(0.0, 0)
    assert dj_doubt.reading(0.1, feedback) is True
    assert dj_doubt.kept() is False and dj_doubt.fresh(feedback) is False, (
        f"M-FW-12: DriverJoint::heard did not set doubt at exact dt={feedback}"
    )
    assert dj_doubt.heartbeat(0, feedback + 1) is False and dj_doubt.lost() is True

    # (8) joints.cpp:99 — DriverJoint::onHeartbeat D51 turn-lost gap (999 ms kept, 1000 ms lost).
    dj_gap_ok = fw.DriverJoint(0.0, 1.0)
    assert dj_gap_ok.heartbeat(0, 0) and dj_gap_ok.reading(0.0, 0)
    assert dj_gap_ok.heartbeat(WATCHDOG_EXPIRED, restart_gap - 1) is True
    assert dj_gap_ok.lost() is False, f"turn lost early at dt={restart_gap - 1}"

    dj_gap_lost = fw.DriverJoint(0.0, 1.0)
    assert dj_gap_lost.heartbeat(0, 0) and dj_gap_lost.reading(0.0, 0)
    assert dj_gap_lost.heartbeat(WATCHDOG_EXPIRED, restart_gap) is False
    assert dj_gap_lost.lost() is True, f"M-FW-6: DriverJoint did not lose turn at exact dt={restart_gap}"


def test_r53_guard_target_step_toward_and_step_targets_sanitization():
    """Council R53 (NEON-R52-1):
    (1) guardTarget() and stepTargets() reject disallowed poses across every D12/D19 facet
        and NaN inputs, holding the prior target and counting rejections (FW-JNT-9).
    (2) stepToward() / guardTarget() / stepTargets() hold current unchanged for non-positive
        or non-finite max_step_rad / dt_s (including NaN, 0, -0.05, +-inf, overflow 1e38)
        without teleporting, stepping backwards, or producing NaN when current == requested
        (FW-JNT-7 + stepToward sanitization)."""
    # (1) Disallowed poses across all 7 facets + NaN rejected by guardTarget() (FW-JNT-9).
    disallowed_cases = [
        (0, np.radians([31.0, 0.0, 0.0]), "abad_range"),
        (0, np.radians([0.0, 61.0, 25.0]), "joint_a_range"),
        (2, np.radians([0.0, -25.0, -61.0]), "joint_b_range"),
        (0, np.radians([0.0, -35.0, 35.0]), "spread_min"),
        (0, np.radians([0.0, 26.0, -26.0]), "spread_max"),
        (0, np.radians([0.0, 46.0, 46.0]), "direction_max"),
        (0, np.radians([0.0, -21.0, -21.0]), "toward_centre_front"),
        (2, np.radians([0.0, 21.0, 21.0]), "toward_centre_rear"),
        (0, [float("nan"), 0.0, 0.0], "nan_abad"),
        (1, [0.0, float("nan"), 0.0], "nan_a"),
        (3, [0.0, 0.0, float("nan")], "nan_b"),
    ]
    cur = np.array([0.0, 0.0, 0.0])
    for leg, bad_req, label in disallowed_cases:
        assert fw.allowed(leg, bad_req) is False, f"{label} expected disallowed"
        assert fw.guard(leg, cur, bad_req, 0.05) is None, f"FW-JNT-9: guardTarget accepted {label}"

    # stepTargets() rejects disallowed poses per leg, holds that leg's target, advances valid legs.
    valid_req = np.array([0.05, 0.05, 0.05])
    for bad_leg, bad_pose in (
        (0, np.radians([31.0, 0.0, 0.0])),
        (1, np.radians([0.0, 26.0, -26.0])),
        (2, np.radians([0.0, 21.0, 21.0])),
        (3, [0.0, float("nan"), 0.0]),
    ):
        targets = np.zeros((4, 3))
        requests = np.tile(valid_req, (4, 1))
        requests[bad_leg] = bad_pose
        nxt, reached, rej = fw.step_targets(targets, requests, [True] * 4, 0.001, settling=False)
        assert rej == 1 and reached is False, (bad_leg, rej, reached)
        assert np.all(np.isfinite(nxt))
        assert np.array_equal(nxt[bad_leg], targets[bad_leg]), f"rejected leg {bad_leg} moved"
        for ok_leg in range(4):
            if ok_leg != bad_leg:
                assert np.allclose(nxt[ok_leg], np.full(3, P.JOINT_SPEED_MAX_RAD_S * 0.001), atol=1e-6)

    # (2) stepToward() / guardTarget() with non-positive / non-finite max_step_rad holds current
    #     for both current != requested and current == requested.
    req_ok = np.array([0.2, 0.2, 0.2])
    assert fw.allowed(0, req_ok) is True
    for bad_step in (-0.05, 0.0, -0.0, float("nan"), float("inf"), float("-inf")):
        for base, dest in (
            ([0.0, 0.0, 0.0], req_ok),
            ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]),
            ([0.1, -0.1, 0.1], [0.1, -0.1, 0.1]),
        ):
            base_f32 = np.asarray(base, dtype=np.float32).astype(float)
            out = fw.guard(0, base, dest, bad_step)
            assert out is not None, f"valid pose rejected for max_step={bad_step}"
            assert np.all(np.isfinite(out)), f"non-finite output for max_step={bad_step}: {out}"
            assert np.array_equal(out, base_f32), (
                f"stepToward did not hold current for max_step={bad_step}, base={base}, dest={dest}: got {out}"
            )

    # Positive finite max_step still rate-limits proportionally and reaches within max_step.
    stepped = fw.guard(0, [0.0, 0.0, 0.0], [0.2, 0.1, -0.1], 0.05)
    assert stepped is not None and np.allclose(stepped, [0.05, 0.025, -0.025], atol=1e-6)
    reached_pt = fw.guard(0, [0.0, 0.0, 0.0], [0.2, 0.1, -0.1], 0.25)
    assert reached_pt is not None and np.allclose(reached_pt, [0.2, 0.1, -0.1], atol=1e-6)

    # (3) stepTargets() with non-positive / non-finite / overflow dt_s holds every target (FW-JNT-7).
    base_targets = np.array([[0.05, 0.0, 0.0]] * 4)
    base_targets_f32 = base_targets.astype(np.float32).astype(float)
    diff_requests = np.array([[0.2, 0.1, -0.1]] * 4)
    for leg in range(4):
        assert fw.allowed(leg, base_targets[leg]) and fw.allowed(leg, diff_requests[leg])
    for settling in (False, True):
        bad_dts = [-1.0, 0.0, -0.0, float("nan"), float("inf"), float("-inf")]
        if not settling:
            bad_dts.append(1e38)  # JOINT_SPEED_MAX_RAD_S (15) * 1e38f overflows to +inf
        for bad_dt in bad_dts:
            nxt, reached, rej = fw.step_targets(base_targets, diff_requests, [True] * 4, bad_dt, settling=settling)
            assert rej == 0 and reached is False, (settling, bad_dt, rej, reached)
            assert np.all(np.isfinite(nxt))
            assert np.array_equal(nxt, base_targets_f32), (
                f"FW-JNT-7: stepTargets moved for dt={bad_dt}, settling={settling}: {nxt}"
            )
            same_nxt, same_reached, same_rej = fw.step_targets(
                base_targets, base_targets, [True] * 4, bad_dt, settling=settling
            )
            assert same_rej == 0 and same_reached is True
            assert np.all(np.isfinite(same_nxt)) and np.array_equal(same_nxt, base_targets_f32)


def test_r53_firmware_safety_joint_gait_and_rollover_guards():
    """Council R53 (NEON-R52-2 & NEON-R52-I1): pin all 5 unpinned firmware guards plus
    the 2 49.7-day uint32 rollover guards:
      (1) safety.cpp:259 & 290 (FW-SAF-9a/9b): tipped_ vs tilted_ on NaN fault tick in Active & Holding
      (2) safety.cpp:119 (FW-SAF-17): !encoder_seen_[i] & !heartbeat_seen_[i] during boot window (< 200 ms)
      (3) safety.cpp:246 (FW-SAF-20): follow_over_ms_ zeroed on Idle -> Active re-arm within 1 s window
      (4) joints.cpp:76 (FW-JNT-10): DriverJoint::onReading rejects non-finite driver_turns_s
      (5) gait.cpp:42 (FW-GAI-3): Gait::step clamps dt_s > GAIT_PERIOD_S (3e38f overflow & 1.5*period)
      (6) safety.cpp:317 (FW-SAF-21): Mode::Fault !fresh reset across 49.7-day uint32 rollover
      (7) joints.cpp:129 (FW-JNT-6): DriverJoint::fresh() !doubt_ guard across 49.7-day uint32 rollover"""
    import math

    timeout = int(P.COMMAND_TIMEOUT_MS)
    feedback = int(P.DRIVER_FEEDBACK_TIMEOUT_MS)
    tilt_rad = math.radians(P.TILT_FAULT_DEG)
    tilt_ms = int(P.TILT_FAULT_MS)
    follow_rad = P.FOLLOW_ERROR_MAX_RAD
    follow_ms = int(P.FOLLOW_ERROR_MS)
    follow_win = int(P.FOLLOW_ERROR_WINDOW_MS)

    def healthy_all(s, t, state=fw.AXIS_CLOSED_LOOP):
        for n in range(1, 13):
            s.heartbeat(n, t, 0, state)
            s.encoder(n, t)

    def boot_active():
        s = fw.Supervisor(timeout, feedback)
        s.limits(tilt_rad, tilt_ms, follow_rad, follow_ms, follow_win)
        for t, en in ((0, False), (10, True), (20, True)):
            healthy_all(s, t, fw.AXIS_CLOSED_LOOP)
            s.command(t, en)
            s.motion(t, 0.0, 0.0, 0)
            assert s.update(t) == (0 if not en else 1)
        return s, 20

    def boot_holding():
        s, t = boot_active()
        for step in range(1, timeout + 2):
            t += 1
            if step % 10 == 0:
                healthy_all(s, t, fw.AXIS_CLOSED_LOOP)
            s.motion(t, 0.0, 0.0, 0)
            mode = s.update(t)
        assert mode == 2
        return s, t

    # (1) safety.cpp:259 & 290 (FW-SAF-9a / FW-SAF-9b): tipped_ vs tilted_ in Active & Holding.
    #     When a tilt stretch includes a tipped reading but ends on a NaN (IMU-stale) tick at
    #     dt == tilt_ms, tilted_ is False while tipped_ is True -> must fault Tilt (4), not ImuStale (8).
    tipped = tilt_rad + 0.15
    for mode_name, expected_mode, boot_fn, send_cmd in (
        ("Active", 1, boot_active, True),
        ("Holding", 2, boot_holding, False),
    ):
        for tipped_tick in (0, tilt_ms // 2):
            sup, t0 = boot_fn()
            t_start = t0 + 1
            for dt in range(tilt_ms + 1):
                t = t_start + dt
                if dt % 10 == 0:
                    healthy_all(sup, t, fw.AXIS_CLOSED_LOOP)
                    if send_cmd:
                        sup.command(t, True)
                tilt_val = tipped if dt == tipped_tick else float("nan")
                sup.motion(t, tilt_val, 0.0, 0)
                m = sup.update(t)
                if dt < tilt_ms:
                    assert m == expected_mode, f"{mode_name} faulted early at dt={dt}"
                else:
                    assert m == 3 and sup.fault() == 4, (
                        f"FW-SAF-9 ({mode_name}, tipped_tick={tipped_tick}): expected FaultCode::Tilt (4) "
                        f"on NaN final tick, got mode={m}, fault={sup.fault()}"
                    )

    # (2) safety.cpp:119 (FW-SAF-17): boot window now_ms < feedback_timeout_ms with missing encoder or heartbeat.
    t_boot = 50
    assert t_boot < feedback
    s_no_enc = fw.Supervisor(timeout, feedback)
    for n in range(1, 13):
        s_no_enc.heartbeat(n, t_boot, 0, fw.AXIS_IDLE)
        if n != 7:
            s_no_enc.encoder(n, t_boot)
    s_no_enc.command(t_boot - 10, False)
    assert s_no_enc.update(t_boot - 10) == 0
    s_no_enc.command(t_boot, True)
    assert s_no_enc.update(t_boot) == 3 and (s_no_enc.fault(), s_no_enc.fault_node()) == (1, 7), (
        f"FW-SAF-17: armed without encoder reading on node 7 at t={t_boot}"
    )

    s_no_hb = fw.Supervisor(timeout, feedback)
    for n in range(1, 13):
        if n != 4:
            s_no_hb.heartbeat(n, t_boot, 0, fw.AXIS_IDLE)
        s_no_hb.encoder(n, t_boot)
    s_no_hb.command(t_boot - 10, False)
    assert s_no_hb.update(t_boot - 10) == 0
    s_no_hb.command(t_boot, True)
    assert s_no_hb.update(t_boot) == 3 and (s_no_hb.fault(), s_no_hb.fault_node()) == (1, 4)

    # (3) safety.cpp:246 (FW-SAF-20): follow_over_ms_ zeroed on Idle -> Active re-arm within follow_window_ms.
    s_rearm, t = boot_active()
    for _ in range(follow_ms - 10):
        t += 1
        if t % 10 == 0:
            healthy_all(s_rearm, t, fw.AXIS_CLOSED_LOOP)
            s_rearm.command(t, True)
        s_rearm.motion(t, 0.0, follow_rad + 0.1, 3)
        assert s_rearm.update(t) == 1
    # Disarm to Idle, then re-arm well inside the 1000 ms sliding window.
    t += 10
    healthy_all(s_rearm, t, fw.AXIS_CLOSED_LOOP)
    s_rearm.command(t, False)
    s_rearm.motion(t, 0.0, 0.0, 0)
    assert s_rearm.update(t) == 0
    t += 10
    healthy_all(s_rearm, t, fw.AXIS_CLOSED_LOOP)
    s_rearm.command(t, True)
    s_rearm.motion(t, 0.0, 0.0, 0)
    assert s_rearm.update(t) == 1
    # Inject 20 ms of following error (< follow_ms): must NOT carry prior 90 ms budget and false-fault.
    for k in range(1, follow_ms + 1):
        t += 1
        if k % 10 == 0:
            healthy_all(s_rearm, t, fw.AXIS_CLOSED_LOOP)
            s_rearm.command(t, True)
        s_rearm.motion(t, 0.0, follow_rad + 0.1, 3)
        m = s_rearm.update(t)
        if k < follow_ms:
            assert m == 1, f"FW-SAF-20: prior following-error budget leaked across re-arm at k={k}"
        else:
            assert m == 3 and (s_rearm.fault(), s_rearm.fault_node()) == (5, 3)

    # (4) joints.cpp:76 (FW-JNT-10): DriverJoint::onReading rejects non-finite driver_turns_s.
    dj = fw.DriverJoint(0.0, 1.0)
    assert dj.reading(0.1, 10, 0.25) is True and dj.kept() is True
    rate0 = dj.rate()
    joint0 = dj.joint()
    assert math.isfinite(rate0) and rate0 != 0.0
    for idx, bad_vel in enumerate((float("nan"), float("inf"), float("-inf")), start=1):
        t_bad = 10 + 10 * idx
        assert dj.reading(0.2, t_bad, bad_vel) is True
        assert dj.kept() is False, f"FW-JNT-10: kept reading with driver_turns_s={bad_vel}"
        assert dj.rate() == rate0 and dj.joint() == joint0
        assert math.isfinite(fw.follow_error(0.0, dj.joint(), dj.rate()))
    # Bad-velocity readings must not refresh heard_ms_ / reading_ms_.
    assert dj.reading(0.2, 10 + feedback - 10, float("nan")) is True and dj.kept() is False
    assert dj.fresh(10 + feedback) is False

    # (5) gait.cpp:42 (FW-GAI-3): Gait::step clamps dt_s > GAIT_PERIOD_S (float32 phase overflow & cap).
    g_huge = fw.Gait()
    feet_huge = g_huge.step(3e38, 300.0, 0.0, 0.0, True)
    assert np.all(np.isfinite(feet_huge)) and math.isfinite(g_huge.phase), (
        f"FW-GAI-3: 3e38 dt_s overflowed gait phase to {g_huge.phase}"
    )
    feet_next = g_huge.step(0.001, 300.0, 0.0, 0.0, True)
    assert np.all(np.isfinite(feet_next)) and math.isfinite(g_huge.phase)

    g_cap = fw.Gait()
    g_cap.step(1.5 * P.GAIT_PERIOD_S, 300.0, 0.0, 0.0, True)
    assert abs(g_cap.phase) < 1e-6, f"FW-GAI-3: dt_s > GAIT_PERIOD_S not clamped (phase={g_cap.phase})"

    # (6) safety.cpp:317 (FW-SAF-21): Mode::Fault !fresh reset survives a 49.7-day uint32 wraparound.
    s_wrap = fw.Supervisor(timeout, feedback)
    healthy_all(s_wrap, 1000, fw.AXIS_IDLE)
    s_wrap.heartbeat(1, 1000, 0x10, fw.AXIS_IDLE)
    s_wrap.command(1000, False)
    assert s_wrap.update(1000) == 0
    s_wrap.command(1010, True)
    assert s_wrap.update(1010) == 3 and s_wrap.fault() == 2  # DriverError -> Mode::Fault
    # Record enable_ = False at t = 1020 while Fault, then let commands go stale at t = 1500.
    s_wrap.command(1020, False)
    assert s_wrap.update(1020) == 3
    assert s_wrap.update(1020 + timeout + 200) == 3  # !fresh in Mode::Fault resets enable_ = True
    # Wrap now_ms by 2^32 ms back into [1020, 1020 + timeout) so commandsFresh() aliases to True.
    t_clear = (1020 + (1 << 32) + 40) & 0xFFFFFFFF
    healthy_all(s_wrap, t_clear, fw.AXIS_IDLE)
    s_wrap.clear_fault(t_clear)
    assert s_wrap.update(t_clear) == 0  # Fault -> Idle
    t_arm = (t_clear + 20) & 0xFFFFFFFF  # >= kClearDrainMs (15) and still < 1020 + timeout
    healthy_all(s_wrap, t_arm, fw.AXIS_IDLE)
    s_wrap.command(t_arm, True)  # single enable=True with no fresh enable=False edge must NOT arm
    assert s_wrap.update(t_arm) == 0, "FW-SAF-21: stale Fault enable_=False survived 49.7-day rollover and armed"

    # (7) joints.cpp:129 (FW-JNT-6): DriverJoint::fresh() !doubt_ guard across 49.7-day uint32 rollover.
    dj_wrap = fw.DriverJoint(0.0, 1.0)
    assert dj_wrap.heartbeat(0, 1000) is True
    assert dj_wrap.reading(0.0, 1000) is True and dj_wrap.kept() is True
    assert dj_wrap.fresh(1000) is True
    # Silence >= feedback sets doubt_=True without advancing reading_ms_ (stays 1000).
    assert dj_wrap.reading(0.1, 1000 + feedback) is True and dj_wrap.kept() is False
    # 49.7 days later, (now_ms - reading_ms_) wraps back to 50 < feedback, yet doubt_ is still True.
    t_alias = (1000 + (1 << 32) + 50) & 0xFFFFFFFF
    assert dj_wrap.fresh(t_alias) is False, "FW-JNT-6: DriverJoint::fresh() returned True while doubt_ across wrap"


def test_r54_battery_monitor_unknown_threshold_and_stale_rollover():
    """Council R54 (OPUS-R53-2): BatteryMonitor reports battery_known=False (not 'ok') before the
    first finite Get_Vbus reply, trips battery_low strictly below BATTERY_LOW_V (killing M7) and
    after >= kVbusStaleMs (2000 ms, uint32 wrap-safe, killing M19), stays clear before first reply
    (killing M6), and ignores non-finite readings."""
    from dog1_pi.link import EXT_BATTERY_KNOWN, STATUS_BATTERY_LOW, Telemetry

    bat = fw.BatteryMonitor()
    # Never seen: known=False, low=False across arbitrary timestamps -> Telemetry reports battery_known=False (unknown).
    for t in (0, 100, 1999, 2000, 50000):
        assert bat.known() is False
        assert bat.low(t) is False, f"M6: unseen BatteryMonitor falsely reported low at t={t}"
        st, ex = bat.apply_telemetry(t, STATUS_BATTERY_LOW, EXT_BATTERY_KNOWN)
        assert (st & STATUS_BATTERY_LOW) == 0
        assert (ex & EXT_BATTERY_KNOWN) == 0
        js = Telemetry(status=st, ext_flags=ex).to_json()
        assert js["battery_low"] is False and js["battery_known"] is False

    # Non-finite readings must be ignored and leave battery unknown.
    for bad_v in (float("nan"), float("inf"), float("-inf")):
        bat.on_reading(bad_v, 500)
        assert bat.known() is False and bat.low(500) is False

    # Nominal reading >= BATTERY_LOW_V (20.4 V): known=True, low=False until kVbusStaleMs (2000 ms).
    bat.on_reading(float(P.BATTERY_LOW_V), 1000)
    assert bat.known() is True
    assert bat.low(1000) is False
    assert bat.low(2999) is False
    st, ex = bat.apply_telemetry(2999, 0, 0)
    js_ok = Telemetry(status=st, ext_flags=ex).to_json()
    assert js_ok["battery_known"] is True and js_ok["battery_low"] is False

    # Stale at >= 2000 ms (M19): low=True, STATUS_BATTERY_LOW set.
    assert bat.low(3000) is True
    st_stale, ex_stale = bat.apply_telemetry(3000, 0, 0)
    assert (st_stale & STATUS_BATTERY_LOW) != 0 and (ex_stale & EXT_BATTERY_KNOWN) != 0

    # Low voltage strictly below BATTERY_LOW_V (kills M7: BATTERY_LOW_V -> 0.0f).
    for low_v in (float(P.BATTERY_LOW_V) - 0.05, 19.0, 0.0):
        bat.on_reading(low_v, 4000)
        assert bat.known() is True
        assert bat.low(4000) is True, f"M7: vbus={low_v} < {P.BATTERY_LOW_V} did not trip battery_low"
        st_low, ex_low = bat.apply_telemetry(4000, 0, 0)
        assert (st_low & STATUS_BATTERY_LOW) != 0 and (ex_low & EXT_BATTERY_KNOWN) != 0

    # Recover to 24.0 V across 49.7-day uint32 rollover.
    t_pre = 0xFFFFFF00
    bat.on_reading(24.0, t_pre)
    assert bat.low((t_pre + 1999) & 0xFFFFFFFF) is False
    assert bat.low((t_pre + 2000) & 0xFFFFFFFF) is True


def test_r54_obstacle_gate_forward_speed_and_telemetry_range_cap():
    """Council R54 (OPUS-R53-6 / I-24): forward-obstacle speed gating lives in compiled C++
    ObstacleStop::gateForwardSpeed (shared by main.cpp and sim/dog1_sim.py, killing M1v) and
    telemetryRangeMm rejects readings above TOF_RANGE_MAX_MM."""
    obs = fw.ObstacleStop()
    # Unseen -> blocked: positive vx zeroed, reverse/zero preserved, NaN zeroed.
    assert obs.blocked(0) is True
    assert obs.gate_forward_speed(350.0, 0) == 0.0
    assert obs.gate_forward_speed(-350.0, 0) == pytest.approx(-350.0)
    assert obs.gate_forward_speed(0.0, 0) == 0.0
    assert obs.gate_forward_speed(float("nan"), 0) == 0.0

    # Clear reading -> forward speed passes through unchanged.
    obs.on_reading(100, True, 950.0, 0.0)
    assert obs.blocked(150) is False
    assert obs.gate_forward_speed(350.0, 150) == pytest.approx(350.0)
    assert obs.gate_forward_speed(-200.0, 150) == pytest.approx(-200.0)

    # I-24: telemetryRangeMm caps strictly at TOF_RANGE_MAX_MM (1350 mm), returning 0 above it.
    assert obs.telemetry_range_mm(float(P.TOF_RANGE_MAX_MM), 150) == int(P.TOF_RANGE_MAX_MM)
    assert obs.telemetry_range_mm(float(P.TOF_RANGE_MAX_MM) + 1.0, 150) == 0
    assert obs.telemetry_range_mm(float("nan"), 150) == 0
    assert obs.telemetry_range_mm(0.0, 150) == 0

    # Obstacle detected -> forward speed zeroed for OBSTACLE_CLEAR_MS while reverse stays free.
    obs.on_reading(200, True, 400.0, 0.0)
    assert obs.gate_forward_speed(400.0, 200) == 0.0
    assert obs.gate_forward_speed(-400.0, 200) == pytest.approx(-400.0)
    obs.on_reading(200 + int(P.OBSTACLE_CLEAR_MS) - 10, True, 950.0, 0.0)
    assert obs.gate_forward_speed(400.0, 200 + int(P.OBSTACLE_CLEAR_MS) - 10) == 0.0
    t_clear = 200 + int(P.OBSTACLE_CLEAR_MS) + 10
    obs.on_reading(t_clear, True, 950.0, 0.0)
    assert obs.gate_forward_speed(400.0, t_clear) == pytest.approx(400.0)

    # Stale reading (>= TOF_STALE_MS) blocks forward speed again.
    t_stale = t_clear + int(P.TOF_STALE_MS)
    assert obs.gate_forward_speed(400.0, t_stale) == 0.0
    assert obs.telemetry_range_mm(950.0, t_stale) == 0

    # Single-source wiring pins: both main.cpp and sim/dog1_sim.py call the shared C++ gate.
    main_src = (ROOT / "firmware" / "src" / "main.cpp").read_text()
    ctrl_tick = main_src.split("void controlTick", 1)[1].split("\n}\n", 1)[0]
    assert "gObstacle.gateForwardSpeed(static_cast<float>(gCmd.vx_mm_s), now_ms)" in ctrl_tick, ctrl_tick
    sim_src = (ROOT / "sim" / "dog1_sim.py").read_text()
    assert "self.obstacle.gate_forward_speed(vx, self.t_ms)" in sim_src


def test_r54_gait_yaw_rate_clamp_pins_g4v():
    """Council R54 (OPUS-R53-8): Gait::step must clamp commanded wz_rad_s to +/-GAIT_YAW_RATE_MAX_RAD_S
    (killing mutant G4v where unbounded int16 wz=+/-32 rad/s blows up yaw stride demand)."""
    wmax = float(P.GAIT_YAW_RATE_MAX_RAD_S)
    neutral = np.array([fw.neutral(leg) for leg in range(4)], dtype=float)

    for sign in (1.0, -1.0):
        g_ref = fw.Gait()
        g_hi = fw.Gait()
        g_huge = fw.Gait()
        g_half = fw.Gait()
        # Converge filtered yaw rate, then compare a full trot cycle at 1 ms ticks.
        for _ in range(25):
            g_ref.step(0.5, 0.0, 0.0, sign * wmax, True)
            g_hi.step(0.5, 0.0, 0.0, sign * 32.0, True)
            g_huge.step(0.5, 0.0, 0.0, sign * 1e6, True)
            g_half.step(0.5, 0.0, 0.0, sign * 0.5 * wmax, True)
        max_excursion = 0.0
        half_diff = 0.0
        for _ in range(500):
            f_ref = g_ref.step(0.001, 0.0, 0.0, sign * wmax, True)
            f_hi = g_hi.step(0.001, 0.0, 0.0, sign * 32.0, True)
            f_huge = g_huge.step(0.001, 0.0, 0.0, sign * 1e6, True)
            f_half = g_half.step(0.001, 0.0, 0.0, sign * 0.5 * wmax, True)
            assert np.allclose(f_hi, f_ref, atol=1e-5), f"G4v: wz={sign * 32.0} diverged from clamped wz={sign * wmax}"
            assert np.allclose(f_huge, f_ref, atol=1e-5), f"G4v: wz={sign * 1e6} diverged from clamped wz={sign * wmax}"
            ex = float(np.linalg.norm(f_hi[:, :2] - neutral[:, :2], axis=1).max())
            max_excursion = max(max_excursion, ex)
            half_diff = max(half_diff, float(np.abs(f_ref - f_half).max()))
        # At wmax=1.0 rad/s, planar yaw excursion is ~25 mm (well below 100 mm GAIT_STEP_HALF_MAX),
        # whereas unclamped wz=32 rad/s slams straight into the 100 mm cap.
        assert 10.0 < max_excursion < 0.5 * float(P.GAIT_STEP_HALF_MAX), max_excursion
        assert half_diff > 5.0, half_diff

    # When trot=False, large wz leaves the gait stationary at neutral.
    g_stand = fw.Gait()
    f_stand = g_stand.step(0.1, 0.0, 0.0, 32.0, False)
    assert g_stand.moving is False
    assert np.allclose(f_stand, neutral, atol=1e-5)


ODRIVE_GUARDS_CPP = r"""
#include <cassert>
#include <cfenv>
#include <cmath>
#include <cstring>
#include "odrive_can.h"
using namespace dog1::odrive;

static Frame dataFrame(uint8_t node, uint8_t cmd, uint8_t len) {
  Frame f{};
  f.id = arbitrationId(node, cmd);
  f.len = len;
  f.rtr = false;
  return f;
}

int main() {
  uint32_t err = 0;
  uint8_t state = 0;
  float a = 0.0f, b = 0.0f, c = 0.0f;

  // (1) OD-1 / O1: isReply() MUST reject remote frames (f.rtr == true), including
  // requestEncoder / requestIq / requestVbus and RTR heartbeat / setInputPos frames.
  assert(!parseEncoder(requestEncoder(3), a, b));
  assert(!parseIq(requestIq(3), a, b));
  assert(!parseVbus(requestVbus(1), a));
  Frame hb_rtr = dataFrame(2, kHeartbeat, 8);
  hb_rtr.rtr = true;
  assert(!parseHeartbeat(hb_rtr, err, state));
  Frame pos_rtr = setInputPos(4, 1.0f, 0.5f, -0.2f);
  pos_rtr.rtr = true;
  assert(!parseSetInputPos(pos_rtr, a, b, c));

  // (2) OD-2 / O3v: isReply() MUST enforce f.len >= min_len for every parser
  // (5 for heartbeat, 4 for vbus, 8 for encoder/iq/setInputPos) and accept exact min_len.
  for (uint8_t len = 0; len < 5; ++len) assert(!parseHeartbeat(dataFrame(2, kHeartbeat, len), err, state));
  assert(parseHeartbeat(dataFrame(2, kHeartbeat, 5), err, state));
  for (uint8_t len = 0; len < 4; ++len) assert(!parseVbus(dataFrame(1, kGetVbus, len), a));
  assert(parseVbus(dataFrame(1, kGetVbus, 4), a));
  for (uint8_t len = 0; len < 8; ++len) {
    assert(!parseEncoder(dataFrame(3, kEncoderEstimates, len), a, b));
    assert(!parseIq(dataFrame(3, kGetIq, len), a, b));
    assert(!parseSetInputPos(dataFrame(4, kSetInputPos, len), a, b, c));
  }
  assert(parseEncoder(dataFrame(3, kEncoderEstimates, 8), a, b));
  assert(parseIq(dataFrame(3, kGetIq, 8), a, b));
  assert(parseSetInputPos(dataFrame(4, kSetInputPos, 8), a, b, c));
  // Wrong command ID rejected even with valid length & rtr=false.
  assert(!parseHeartbeat(dataFrame(2, kGetVbus, 8), err, state));

  // (3) OD-3: saturate16() in setInputPos() maps NaN -> 0 and saturates out-of-range /
  // infinite / extreme finite feed-forwards to [+32.767, -32.768] without int16 wrap or FENV errors.
  {
    std::feclearexcept(FE_ALL_EXCEPT);
    const Frame f_nan = setInputPos(5, 1.25f, NAN, NAN);
    assert(std::fetestexcept(FE_INVALID | FE_OVERFLOW) == 0);
    assert(parseSetInputPos(f_nan, a, b, c));
    assert(fabsf(a - 1.25f) < 1e-6f && b == 0.0f && c == 0.0f);
  }
  const float pos_vals[] = {50.0f, 1e20f, INFINITY};
  const float neg_vals[] = {-50.0f, -1e20f, -INFINITY};
  for (size_t i = 0; i < 3; ++i) {
    std::feclearexcept(FE_ALL_EXCEPT);
    const Frame f = setInputPos(5, -0.5f, pos_vals[i], neg_vals[i]);
    assert(std::fetestexcept(FE_INVALID | FE_OVERFLOW) == 0);
    assert(parseSetInputPos(f, a, b, c));
    assert(fabsf(a + 0.5f) < 1e-6f);
    assert(fabsf(b - 32.767f) < 1e-5f);
    assert(fabsf(c + 32.768f) < 1e-5f);
  }
  return 0;
}
"""


def test_r54_odrive_can_rtr_dlc_and_saturate16_guards(tmp_path):
    """Council R54 (CARBON-R53-1 / I-4): pin odrive_can.cpp isReply() !f.rtr (OD-1/O1),
    f.len >= min_len (OD-2/O3v), and saturate16() NaN/Inf/int16 clamping (OD-3)."""
    src, exe = tmp_path / "odrive_guards.cpp", tmp_path / "odrive_guards"
    src.write_text(ODRIVE_GUARDS_CPP)
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Wdouble-promotion", "-Werror",
                    f"-I{ROOT / 'firmware' / 'include'}", str(src), str(ROOT / "firmware" / "src" / "odrive_can.cpp"),
                    "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)


def test_r55_gen_params_and_gen_limits_atomic_write(tmp_path, monkeypatch):
    """Council R55 (NEON-R54-2): firmware/gen_params.py::generate() and app/gen_limits.py::main()
    commit generated files atomically via unique sibling temp files + os.replace(), preventing
    0-byte or partially written reads under concurrent writers and leaving zero orphan .tmp files."""
    import importlib.util
    import threading
    from pathlib import Path

    def _load(name: str, path: Path):
        spec = importlib.util.spec_from_file_location(name, path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod

    # (1) firmware/gen_params.py::generate() concurrent writers + continuous readers.
    gp = _load("dog1_gen_params_r55_atomic", ROOT / "firmware" / "gen_params.py")
    fake_proj = tmp_path / "firmware"
    out = gp.generate(fake_proj)
    text_a = out.read_text(encoding="utf-8")
    text_b = text_a + "// atomic-variant-b\n"
    assert len(text_a) > 2000 and text_a != text_b

    toggle_lock = threading.Lock()
    toggle = [0]

    def alternating_render(_P):
        with toggle_lock:
            toggle[0] += 1
            return text_a if (toggle[0] & 1) else text_b

    monkeypatch.setattr(gp, "render", alternating_render)

    stop = threading.Event()
    anomalies: list[str] = []
    reads = [0]
    read_lock = threading.Lock()
    barrier = threading.Barrier(4)

    def gp_writer() -> None:
        barrier.wait(timeout=10.0)
        for _ in range(250):
            try:
                gp.generate(fake_proj)
            except BaseException as exc:  # pragma: no cover - asserted empty below
                anomalies.append(f"writer error: {exc!r}")

    def gp_reader() -> None:
        barrier.wait(timeout=10.0)
        local_reads = 0
        while not stop.is_set() or local_reads < 100:
            try:
                content = out.read_text(encoding="utf-8")
            except BaseException as exc:  # pragma: no cover
                anomalies.append(f"reader error: {exc!r}")
                break
            local_reads += 1
            if content not in (text_a, text_b):
                anomalies.append(f"non-atomic header read: len={len(content)} (expected {len(text_a)} or {len(text_b)})")
                if len(anomalies) >= 10:
                    break
        with read_lock:
            reads[0] += local_reads

    writers = [threading.Thread(target=gp_writer) for _ in range(2)]
    readers = [threading.Thread(target=gp_reader) for _ in range(2)]
    for t in [*writers, *readers]:
        t.start()
    for t in writers:
        t.join(timeout=30.0)
        assert not t.is_alive(), "gen_params writer hung"
    stop.set()
    for t in readers:
        t.join(timeout=30.0)
        assert not t.is_alive(), "gen_params reader hung"

    assert reads[0] >= 200, f"expected high-rate concurrent reads, got {reads[0]}"
    assert anomalies == [], f"NEON-R54-2 non-atomic gen_params reads/writes: {anomalies[:5]}"
    assert sorted(p.name for p in out.parent.iterdir()) == ["dog1_params.h"]

    # Failed os.replace() cleans up temp file and preserves the previous valid header intact.
    before_fail = out.read_text(encoding="utf-8")
    monkeypatch.setattr(gp, "render", lambda _P: before_fail + "// fail-payload\n")
    orig_replace = gp.os.replace

    def fail_replace(src, dst):
        raise OSError("injected replace failure")

    monkeypatch.setattr(gp.os, "replace", fail_replace)
    with pytest.raises(OSError, match="injected replace failure"):
        gp.generate(fake_proj)
    monkeypatch.setattr(gp.os, "replace", orig_replace)
    assert out.read_text(encoding="utf-8") == before_fail
    assert sorted(p.name for p in out.parent.iterdir()) == ["dog1_params.h"]

    # (2) app/gen_limits.py::main() atomic write parity under concurrent writers + readers.
    gl = _load("dog1_gen_limits_r55_atomic", ROOT / "app" / "gen_limits.py")
    lim_out = tmp_path / "app" / "src" / "limits.json"
    monkeypatch.setattr(gl, "ROOT", tmp_path)
    monkeypatch.setattr(gl, "OUT", lim_out)
    lim_a = gl.render()
    lim_b = lim_a + "\n"
    assert gl.main([]) == 0
    assert lim_out.read_text(encoding="utf-8") == lim_a

    lim_toggle = [0]

    def alternating_limits():
        with toggle_lock:
            lim_toggle[0] += 1
            return lim_a if (lim_toggle[0] & 1) else lim_b

    monkeypatch.setattr(gl, "render", alternating_limits)
    stop.clear()
    anomalies.clear()
    reads[0] = 0
    barrier = threading.Barrier(4)

    def gl_writer() -> None:
        barrier.wait(timeout=10.0)
        for _ in range(150):
            try:
                rc = gl.main([])
                if rc != 0:
                    anomalies.append(f"gen_limits rc={rc}")
            except BaseException as exc:  # pragma: no cover
                anomalies.append(f"gen_limits writer error: {exc!r}")

    def gl_reader() -> None:
        barrier.wait(timeout=10.0)
        local_reads = 0
        while not stop.is_set() or local_reads < 100:
            try:
                content = lim_out.read_text(encoding="utf-8")
            except BaseException as exc:  # pragma: no cover
                anomalies.append(f"gen_limits reader error: {exc!r}")
                break
            local_reads += 1
            if content not in (lim_a, lim_b):
                anomalies.append(f"non-atomic limits.json read: len={len(content)}")
                if len(anomalies) >= 10:
                    break
        with read_lock:
            reads[0] += local_reads

    writers = [threading.Thread(target=gl_writer) for _ in range(2)]
    readers = [threading.Thread(target=gl_reader) for _ in range(2)]
    for t in [*writers, *readers]:
        t.start()
    for t in writers:
        t.join(timeout=30.0)
        assert not t.is_alive(), "gen_limits writer hung"
    stop.set()
    for t in readers:
        t.join(timeout=30.0)
        assert not t.is_alive(), "gen_limits reader hung"

    assert reads[0] >= 200, f"expected high-rate concurrent limits reads, got {reads[0]}"
    assert anomalies == [], f"NEON-R54-2 non-atomic gen_limits reads/writes: {anomalies[:5]}"
    assert sorted(p.name for p in lim_out.parent.iterdir()) == ["limits.json"]

    # Failed os.replace() cleans up temp file and preserves limits.json intact.
    before_lim_fail = lim_out.read_text(encoding="utf-8")
    monkeypatch.setattr(gl, "render", lambda: '{"partial": true}\n')
    monkeypatch.setattr(gl.os, "replace", fail_replace)
    with pytest.raises(OSError, match="injected replace failure"):
        gl.main([])
    monkeypatch.setattr(gl.os, "replace", orig_replace)
    assert lim_out.read_text(encoding="utf-8") == before_lim_fail
    assert sorted(p.name for p in lim_out.parent.iterdir()) == ["limits.json"]
