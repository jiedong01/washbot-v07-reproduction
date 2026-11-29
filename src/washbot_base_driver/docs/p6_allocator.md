# P6 RC1 persistent range allocator: candidate only

This is a socket-free C++ component, not an installed driver or a running P6
owner. No actual MCU, chassis, camera or spray device has been exercised. The
production node, menu, state-directory provisioning and their integration still
need implementation and independent review. There is no production init tool in
this candidate and normal launch does not use this allocator.

## Contract and integration obligations

- A future owner must use one fixed, explicitly configured and protected state
  directory for this MCU, acquire its lock and hold the `Allocator` object for
  the entire owner lifetime. All other candidate owners must use the same
  directory. `flock` is advisory: a program using a different directory, or
  ignoring the lock, is outside this guarantee. The network socket must also be
  bound exclusively, without reuse, before any OPEN. The allocator is not an
  authentication boundary or an independent proof that only one socket exists.
- `Allocator::provision(directory)` is an explicit one-time setup operation;
  it only accepts an existing, empty, canonical absolute-path directory. The
  same path rule applies when opening existing state: no trailing slash,
  repeated slash, `.` or `..` components, embedded NUL, or root-only path.
  Ambiguous paths are rejected rather than rewritten; the final component may
  not be a symlink. Never call it
  automatically on owner startup or as a response to missing/corrupt state.
  Provisioning and startup require a local directory owned by the process user,
  mode `0700`; state slots must be regular, singly-linked, owner-owned `0600`
  files. The final directory and slot files may not be symlinks. Owner startup
  must explain missing state and fail closed. Establish and document a safe
  operational provisioning procedure before use; this candidate provides only
  the C++ API, not permission to reset existing state.
- Open the allocator, reserve both a nonzero `uint64` handle block and a
  nonzero `uint32` wire-session block, and retain the lock **before** exposing
  any handle or sending OPEN. Ranges are `(seed, limit]`, no wrap is allowed,
  and previously reserved but unused IDs are deliberately lost after restart.
  Never use a ROS handle, randomness or a clock to fabricate a durable range.
  The owner must pass the reserved limits into Session and fail closed if the
  observed MCU high-water leaves no usable value. Do not convert an unknown or
  restored high-water into a successful OPEN or reset it by provisioning.
- Two canonical, checksummed records contain both high-water values and a
  generation. The checksum detects accidental corruption, not intentional
  forgery. A reservation writes and fsyncs each temporary slot, checks its
  close result before atomic rename, then fsyncs the directory before returning.
  The fd is invalidated before close and close is not retried on Linux errors.
  A close failure returns no range, poisons the current instance, and prevents
  successful provisioning; any incomplete state needs explicit recovery.
  Provision also fsyncs
  the parent directory. If exactly one generation ahead with both counters
  advancing, recovery takes the larger record and repairs the older one; other
  detectable disagreement, missing/corrupt slots, unsafe metadata, exhaustion,
  and active directory replacement fail closed. An uncertain write or storage
  validation error poisons the current instance. Interrupted temp files are
  removed only after both committed records validate.
- This relies on filesystem and hardware honoring file/parent/directory fsync,
  atomic same-directory rename and `flock` semantics. Those assumptions have
  not been validated for arbitrary filesystems, remounts, storage hardware,
  cross-host shared storage, or power loss. A full external restore of both
  slots or deletion/recreation of the entire directory cannot be detected by
  these local files alone; a separate, independently protected monotonic floor
  or operational recovery procedure is required for that threat. Do not claim
  global or cross-machine uniqueness from these files.

## First range, concurrency, and fork boundaries

New provisioning sets the handle high-water to 1, permanently excluding handle
1: reserving 3 handles gives `(1,4]`. This ensures the seed is nonzero for the
existing Session API; session high-water still starts at 0. Overflow checks
include that reserved first handle. Legacy records with handle high-water 0
are rejected without mutation or automatic reinitialization. Existing valid
nonzero high-water records continue strictly above their stored values. This
candidate was not installed or connected to production by this task; it is not
possible to exclude independently created state elsewhere, so any such state
requires a separate migration decision.

Each instance records its creating PID. `reserve` checks PID before touching
its nonblocking atomic admission flag, rejects overlapping calls, and holds the
flag across validation, durable writes and in-memory update. A child must not
use an inherited instance, Session, socket, already-issued range or handle;
the allocator cannot revoke those other objects. Avoid fork after owner startup.
The child destructor only closes its own inherited descriptor and never uses
`LOCK_UN`; an inherited fd can keep the parent's flock alive after parent exit
until the child closes it or exits/execs. Copy and move are disabled; callers
must join all `reserve` calls before destruction. POSIX restricts C++ operations
in a multithreaded child after fork before exec, so a PID guard is not a promise
that arbitrary C++ operations in that context are safe.

## Test boundary

`test_p6_allocator` covers repeat provisioning, restart ranges, the first range
with the production Session constructor/acquire using a fixed in-memory LINK,
concurrent same-instance rejection, inherited-fork rejection while a writer is
paused, retained parent locking after child close, independent-process contention,
a simulated one-slot interrupted update,
missing/corrupt slots, detectable rollback, symlink/permission/directory
replacement, sticky faults, and numeric exhaustion. The test-only preload
fixture injects EIO before, or terminates a child process after, specific fsync
and rename calls; it also closes the temporary descriptor for real then injects
close EIO, checks no retry, provisioning failure, poisoned instance and restart
recovery. A failed call returns no range. An uncommitted temporary
slot is not itself evidence of an externally used range; recovery advances past
committed high-water values when present. This simulates process exit and syscall
failures, not actual power
failure, storage flush correctness, physical MCU behavior, ROS operation, or a
complete production install. The test helper and fault injector are not
installed. The new header and library are also excluded from installation while
integration remains unfinished.

For the task's private candidate, configure and build the six test targets
serially; never point the build or test state at a production state directory:

```bash
source /opt/ros/humble/setup.bash
cmake -S "$W/src/washbot_base_driver" -B "$D/build" \
  -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug \
  '-DCMAKE_CXX_FLAGS_DEBUG=-O0 -g0 --param=ggc-min-expand=5 --param=ggc-min-heapsize=16384' \
  -Dwashbot_msgs_DIR="$W/install_v2/washbot_msgs/share/washbot_msgs/cmake"
(ulimit -v 1572864; cmake --build "$D/build" --target \
  test_p6_allocator p6_allocator_fault_helper p6_allocator_fault_inject \
  test_p6_allocator_session test_p6_allocator_concurrency p6_allocator_concurrency_gate --parallel 1)
(ulimit -v 1572864; bash "$T/run_isolated_v2.sh" ctest \
  --test-dir "$D/build" -R '^test_p6_allocator$' --output-on-failure -V)
```

Here `T` is the phase-one private task root, `W="$T/workspace"`, and `D` is a
new task-private build/evidence directory. The test creates fresh subdirectories
under `D/build/p6_allocator_test_runs`; it never cleans another task's files.
