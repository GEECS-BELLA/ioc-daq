# ioc-daq

The multifunction-DAQ image of GEECS-BELLA's native EPICS IOCs:
epics-containers' `epics-base` developer image plus asyn, busy and calc from
upstream ibek-support recipes, and `epics-modules/measComp` (drvMultiFunction
only) over MCC's open uldaq library from our recipe in
`ibek-support-geecs/measComp/`. What the driver sends at start: `README.md`.

- **Instances** live in GEECS-BELLA/geecs-epics, not here: `daqtest1`
  (USB-1808X, `services/undulator/daq/daqtest1`, profile `bench-daq`).
  Records come from the `measComp.MultiFunction` entity: upstream's
  `<model>.substitutions`, or the instance's own file (`substitutions`;
  the USB-1808's needs one, README "The entity").
- **NI USB-621x** (`niusb/`, ours, README "NI USB-621x"): the C++ driver
  must keep making exactly the requests of the Python reference and of the
  NI-DAQmx fixture (`pytest tests/`); NI's firmware never enters this
  repository or the image (geecs-epics decision 23), only its file names
  and SHA-256 sums. Bench instance owed in geecs-epics.
- **NI USB-6008** (`niusb/`, `NiUsb6008.*` and `drvNiUsb6008.cpp`, README "NI
  USB-6008"): no firmware; held to `python/ni6008.py` and
  `tests/fixtures/daqmx-6008.json` the same way. Phases A and B passed on a
  USB-6008 from Linux (2026-11-18: the Python reference, the IOC over CA);
  owed: the soak and a replug while running.
- **NI USB-6525** (`niusb/`, `NiUsb6525.*` and `drvNiUsb6525.cpp`, README "NI
  USB-6525"): 8 relays and 8 inputs, no firmware; held to
  `tests/fixtures/daqmx-6525.json`. The relays drive the VISA plungers. With
  `relays_file` the driver saves the byte last written and writes it back at
  each open, start and reconnect (the maintainer, 2026-12-22); without one an
  IOC start or reconnect writes nothing (the 2026-12-04 rule, (b)). The unit
  ignores the relay message's mask (the bench, 2026-12-04), so every write is
  the whole byte and a one-line write (`Bo<n>`) is refused until all eight
  lines are known since the open (the restore, or one `BoWord` write, whose
  value must be the relays' actual state).
- **Why ours.** No epics-containers image or ibek-support recipe carries
  measComp (checked 2026-10-30). uldaq is MIT and built from source here, so
  the image may be published (no decision 12 restriction). A LabJack driver,
  if one is ever needed, joins this image (decision 11: named by family).
- **Images.** As ioc-plc: CI publishes on a git tag, CalVer `YYYY.M.N`
  (never re-push a tag), `ghcr.io/geecs-bella/ioc-daq-runtime:<tag>` and
  `-developer`, both made public once after the first tag. A pre-release tag
  (`2026.10.1b1`) for bench work from a branch. A local build:
  `DOCKER_DEFAULT_PLATFORM=linux/amd64 TARGET=runtime TAG=ioc-daq:local ./build`.
- **Pins.** geecs-epics' compose files pin the tag (from the first tag on;
  before it, the bench ran a host build); a bump is a tag here and one line
  there, then `pull <service>` and recreate on the host.
- **Merging**: after a fresh-context review dispositioned on the PR, and the
  bench proof for anything that changes what reaches a device. Rules and
  program state: geecs-epics `CLAUDE.md`.
