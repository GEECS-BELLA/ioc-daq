"""The C++ driver (niusb/, built natively) against the NI-DAQmx capture, the
Python reference and the fake."""
import json
import os
import shutil
import subprocess

import pytest

import replay

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "cpp", "build")

pytestmark = pytest.mark.skipif(shutil.which("make") is None or shutil.which(os.environ.get("CXX", "c++")) is None,
                                reason="no native C++ toolchain")


@pytest.fixture(scope="module")
def tools():
    subprocess.run(["make", "-C", os.path.join(HERE, "cpp")], check=True, capture_output=True)
    return BUILD


def run_replay(tools, tmp_path, names, calls):
    path = tmp_path / "script.txt"
    path.write_text(replay.script(replay.fixture(), names, calls))
    out = subprocess.run([os.path.join(tools, "niusb_replay"), str(path)], check=True, capture_output=True, text=True)
    return out.stdout.splitlines()


@pytest.mark.parametrize("case,names,calls", replay.CASES, ids=[c[0] for c in replay.CASES])
def test_requests_match_daqmx_and_python(tools, tmp_path, case, names, calls):
    sections = replay.fixture()
    lines = run_replay(tools, tmp_path, names, calls)
    assert not [x for x in lines if x.startswith("error")], lines
    got = replay.requests(lines)
    py, _ = replay.run_python(sections, names, calls)
    assert got == py, "C++ and the Python reference differ"
    if case == "do":
        got.remove("ep01 " + replay.DO_SKIPPED)
    assert got == replay.expected(sections, names)


def test_results_match_python(tools, tmp_path):
    sections = replay.fixture()
    lines = run_replay(tools, tmp_path, ["ao0 0V 1V 0V"], replay.AO_STEPS)
    _, py = replay.run_python(sections, ["ao0 0V 1V 0V"], replay.AO_STEPS)
    cpp_ai = [[float(v) for v in x.split()[2:]] for x in lines if x.startswith("result ai")]
    cpp_ao = [int(x.split()[2]) for x in lines if x.startswith("result ao")]
    assert cpp_ao == [r[1] for r in py if r[0] == "ao"]
    for got, want in zip(cpp_ai, [r[1] for r in py if r[0] == "ai"]):
        assert got == pytest.approx(want, abs=1e-6)


def test_fake(tools):
    out = subprocess.run([os.path.join(tools, "niusb_fake")], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout
    assert "FAIL" not in out.stdout


def test_firmware_sums(tools, tmp_path):
    """The C++ SHA-256 agrees with hashlib, through the refusal message."""
    import hashlib
    names = ["usb621x.cfg", "usb621x0.cfg", "usb621x1.cfg", "SlicFpga.cfg", "STC3Lite.cfg"]
    for n in names:
        (tmp_path / n).write_bytes(b"abc" * 9000)
    path = tmp_path / "script.txt"
    path.write_text("")
    # niusb_fake has no firmware entry point; the sum is checked through the replay tool's sibling:
    src = os.path.join(HERE, "cpp", "sha_check.cpp")
    exe = os.path.join(BUILD, "sha_check")
    subprocess.run(["make", "-C", os.path.join(HERE, "cpp"), "build/sha_check"], check=True, capture_output=True)
    out = subprocess.run([exe, str(tmp_path)], capture_output=True, text=True)
    assert out.returncode == 1
    assert "usb621x.cfg" in out.stdout
    assert hashlib.sha256(b"abc" * 9000).hexdigest() in out.stdout
    assert os.path.exists(src)


# ------------------------------------------------------------------ USB-6008
import replay6008  # noqa: E402


def run_replay6008(tools, tmp_path, names, calls):
    path = tmp_path / "script6008.txt"
    path.write_text(replay6008.script(replay6008.fixture()["sections"], names, calls))
    out = subprocess.run([os.path.join(tools, "niusb6008_replay"), str(path)], check=True, capture_output=True,
                         text=True)
    return out.stdout.splitlines()


@pytest.mark.parametrize("case,names,calls", replay6008.CASES, ids=[c[0] for c in replay6008.CASES])
def test_6008_requests_match_daqmx_and_python(tools, tmp_path, case, names, calls):
    sections = replay6008.fixture()["sections"]
    lines = run_replay6008(tools, tmp_path, names, calls)
    assert not [x for x in lines if x.startswith("error")], lines
    got = replay6008.requests(lines)
    py, _ = replay6008.run_python(sections, names, calls)
    assert got == py, "C++ and the Python reference differ"
    assert got == replay6008.expected(sections, names)


@pytest.mark.parametrize("case", ["open", "ao0", "ao1", "do", "diff-1V", "diff-20V", "timed-2ch", "di1"])
def test_6008_results_match_python(tools, tmp_path, case):
    _, names, calls = next(c for c in replay6008.CASES if c[0] == case)
    sections = replay6008.fixture()["sections"]
    lines = [x.split()[1:] for x in run_replay6008(tools, tmp_path, names, calls) if x.startswith("result")]
    _, py = replay6008.run_python(sections, names, calls)
    assert [x[0] for x in lines] == [r[0] for r in py]
    for got, (kind, want) in zip(lines, py):
        if kind == "open":
            assert got[1] == want
        elif kind == "ai":
            assert [float(v) for v in got[1:]] == pytest.approx(want, abs=1e-9)
        elif kind == "timed":
            first = [want[i % len(want)][i // len(want)] for i in range(6)]  # interleaved
            assert int(got[1]) == sum(len(ch) for ch in want)
            assert [float(v) for v in got[2:]] == pytest.approx(first, abs=1e-9)
        else:
            assert int(got[1]) == want


def test_6008_fake(tools):
    out = subprocess.run([os.path.join(tools, "niusb6008_fake")], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout
    assert "FAIL" not in out.stdout


# ------------------------------------------------------------------ USB-6525
FIXTURE6525 = os.path.join(HERE, "fixtures", "daqmx-6525.json")
RELAY_OFF = "000100140010010904020000000000ff00000000"   # mask ff, every relay off
DI_START, DI_READ = "00010010000c010a0405000000000003", "0001000c0008010804020000"


def fixture6525():
    with open(FIXTURE6525) as f:
        return json.load(f)["sections"]


def relay_values(events):
    """The relay byte of each of NI-DAQmx's relay writes (mask ff), in order."""
    out = []
    for ev in events:
        h = ev.get("hex", "")
        if ev.get("out") == "ep01" and h[14:20] == "090402":
            assert h[24:32] == "000000ff", "NI-DAQmx wrote a mask other than ff"
            out.append(h[-2:])
    return out


def run6525(tools, tmp_path, sections, names, calls):
    path = tmp_path / "script6525.txt"
    lines = ["ep81 %d %s" % (after, h) for ep, after, h in replay6008.gated(sections, names)]
    path.write_text("\n".join(lines + calls) + "\n")
    out = subprocess.run([os.path.join(tools, "niusb6525_replay"), str(path)], check=True, capture_output=True,
                         text=True)
    lines = out.stdout.splitlines()
    assert not [x for x in lines if x.startswith("error")], lines
    return lines


def test_6525_di_matches_daqmx(tools, tmp_path):
    """Five reads in one DI task: NI-DAQmx's task start once, then a read each."""
    sections = fixture6525()
    lines = run6525(tools, tmp_path, sections, ["di-read"], ["open"] + ["di"] * 5)
    assert replay6008.requests(lines) == replay6008.expected(sections, ["di-read"])
    assert [x for x in lines if x.startswith("result di")] == ["result di 0 raw 0"] * 5


def test_6525_clear_matches_daqmx(tools, tmp_path):
    sections = fixture6525()
    lines = run6525(tools, tmp_path, sections, ["clear"], ["open", "di"])
    assert replay6008.requests(lines) == replay6008.expected(sections, ["clear"])


def test_6525_relay_words_match_daqmx(tools, tmp_path):
    """Whole-byte writes (BoWord) are NI-DAQmx's messages byte for byte."""
    sections = fixture6525()
    values = relay_values(sections["relay-writes"])
    assert values == ["01", "00", "02", "00", "04", "00", "08", "00", "10", "00", "20", "00", "40", "00", "80", "00",
                      "a5", "00"]
    lines = run6525(tools, tmp_path, sections, ["relay-writes"], ["open"] + ["relay %s ff" % v for v in values])
    assert replay6008.requests(lines) == replay6008.expected(sections, ["relay-writes"])
    assert [x for x in lines if x.startswith("result relay")][-1] == "result relay 0 known 255"


def test_6525_plugin(tools, tmp_path):
    """NI-DAQmx's start of the unit: our open sends none of it but, with
    relays_off_at_open, its all-off message; the DI task after it is ours."""
    events = fixture6525()["plug-in"]
    sent = [ev["hex"] for ev in events if ev.get("out") == "ep01"]
    assert RELAY_OFF in sent and sent[-2:] == [DI_START, DI_READ]
    # keep only the exchanges our driver makes: the all-off and the DI task
    keep, out = {RELAY_OFF, DI_START, DI_READ}, []
    for i, ev in enumerate(events):
        if ev.get("out") == "ep01" and ev["hex"] in keep:
            out += [ev, events[i + 1]]
    sections = {"ours": out}
    lines = run6525(tools, tmp_path, sections, ["ours"], ["open-off", "di"])
    assert replay6008.requests(lines) == ["ep01 " + h for h in (RELAY_OFF, DI_START, DI_READ)]
    assert "result open REPLAY known 255" in lines
    lines = run6525(tools, tmp_path, {"ours": out[2:]}, ["ours"], ["open", "di"])
    assert replay6008.requests(lines) == ["ep01 " + h for h in (DI_START, DI_READ)]


def test_6525_fake(tools):
    out = subprocess.run([os.path.join(tools, "niusb6525_fake")], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout
    assert "FAIL" not in out.stdout
