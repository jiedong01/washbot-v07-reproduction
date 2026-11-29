# P6 RC1 0x15 spray codec (test and integration boundary)

This is a stateless wire codec, not an actuator client, ROS owner, session
authority, or proof of execution. It never opens a device or socket. The
8-byte CommandBody is intended for the future P6DeviceSubmit path; its mask
selects exactly one of height, pitch, water, foam. The remaining fields and
reserved byte must be zero. The wire format permits all u16 height / i16 pitch
values; actual MCU admission depends on its configuration and authority.
For the source snapshot used here, height is 42..1444 mm and pitch is
0..2094 mrad, while SPRAY_PITCH_INSTALLED defaults to 0. These are
configuration evidence, not verified physical capability.

The command wrapper requires nonzero boot/session/request and uses the common
RC1 envelope. A valid body/frame, an ACCEPTED response, and enqueueing are not
completion or arrival. Multi-mask is locally rejected; the MCU wire validator
silently drops malformed masks, so no UNSUPPORTED response may be inferred.

State parsing validates the complete RC1 envelope (version/direction/length/
CRC) and the MCU wire-level fields, separately. Wire accepts zero state
session/request IDs and some raw values even when validity is absent: raw fields
are retained. State fields are public and may be changed after decoding.
structurally_valid() checks all wire-level constraints on the current contents.
Accessors return nullopt if the whole structure is invalid or their validity bit
is clear. available() returns false for either an invalid structure or an unset
availability bit: first check structurally_valid(), and do not equate false
alone with confirmed physical absence. GPIO water/foam outputs are not evidence
of actual valve movement or flow.
Axis stopped is not reached; no per-axis fault is present. The source validator
does not impose extra fault-to-mask or motion-to-valid relationships; the
accessors refuse to interpret motion without the corresponding valid bit.

All decoders are pure parsers. The future socket owner must verify the exact
source endpoint and perform boot/session, sequence/freshness and the common
request/response association checks before acting on a state. Even
structurally_valid() does not prove the source, current boot or session,
freshness, execution or physical completion. matches_context requires structure
and exact nonzero ID equality, but it neither verifies source/freshness nor
proves that an individual axis reached a target: the MCU has a shared latest
device request ID.

## Testing

Only the pure gtest is registered with CTest. The socket integration is never
installed or registered with normal colcon/CTest. A regular clone does not yet
contain a shared isolation wrapper or a ready-made ROS installation. A future
integration acceptance entry point must provide and verify the wrapper; select
one explicitly before running any socket test. It must invoke its arguments as
the command inside a network namespace with loopback only and a separate /dev
with no physical serial devices, and must fail closed if the physical MCU is
reachable. The fixture also checks these restrictions before its test traffic.
The following example assumes a separately prepared task directory with
workspace and install_v2 dependencies; adapt preparation to the environment:

```bash
: "${WASHBOT_P6_TASK_DIR:?Set the task directory containing workspace}"
: "${WASHBOT_P6_ISOLATION_WRAPPER:?Select a verified isolation wrapper}"
T="$WASHBOT_P6_TASK_DIR"
W="$T/workspace"
test -f "$WASHBOT_P6_ISOLATION_WRAPPER"
mkdir -p "$T/tmp_p6_spray"
export TMPDIR="$T/tmp_p6_spray" CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source "$W/install_v2/setup.bash"
cmake -S "$W/src/washbot_base_driver" -B "$T/build_p6_driver_codec" -DBUILD_TESTING=ON
cmake --build "$T/build_p6_driver_codec" --target test_protocol6_spray_rc1 protocol6_spray_isolated_codec --parallel 1
ctest --test-dir "$T/build_p6_driver_codec" -R '^test_protocol6_spray_rc1$' --output-on-failure
bash "$WASHBOT_P6_ISOLATION_WRAPPER" python3 "$W/src/washbot_base_driver/test/protocol6_spray_isolated.py" "$T/build_p6_driver_codec/protocol6_spray_isolated_codec"
```

The verified isolation wrapper is mandatory for *every* socket test. The
Python fixture independently checks that no non-loopback interface is up, no
serial devices are exposed and no physical MCU route exists. Its peer, states
and injected faults are synthetic; they do not verify actual hardware or device
safety. Never run the peer against a physical network. No full ROS owner starts.

The golden water request and state are literal bytes copied from protocol6.md
section 15.13. Source-hash-matched P6Wire_ValidatePayload comparisons and
red/green and isolated test logs belong in the task's evidence directory.
