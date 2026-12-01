# ADR 0012: Retained callback gates for GZBridge lifetime

- Status: Accepted for the F.4 offline repair; live qualification remains blocked.
- Scope: Validation-only pinned PX4 GZBridge patch; AeroTwin C++ core unchanged.

## Context

Gazebo Transport 13.6.0 unsubscribe removes registrations without joining active
or copied handlers. GZBridge and three owned feedback helpers register raw target
pointers. F.3 observer stop also released state while tickets could still use it.
An enabled flag or counter inside the destructible target cannot protect delayed
entry. The earlier unsubscribe-quiescence claim is superseded.

## Decision

Register all 14 Node subscriptions through closures owning a shared CallbackGate.
Each closure retains the gate independently of its raw target. Entry atomically
increments a combined closed-bit/active-count word and examines the previous
closed bit before touching the target. Rejected entries decrement and return.
Accepted entries release a scoped lease after target work. Owner shutdown closes
admission, unsubscribes and waits with acquire loads before deleting any targets.
Release decrements synchronize prior callback writes with teardown. No target
mutex or Transport lock is held during the wait. Entry uses no retry, allocation
or I/O. A gate is single-use; close/wait are idempotent owner operations.

Observer tickets separately own shared State and an observer gate lease. Static
finish uses ticket state; abandonment counts loss/error. Closing observer
admission and waiting precedes the writer stop/drain/join, FIFO close and state
release. No deadline permits freeing resources still used by a callback.

Normal shutdown fences before exit_and_cleanup on the shared rate_ctrl queue.
Initialization-failure deletion fences before delete; mixer scheduling is deferred
until all initialization succeeds, and gimbal periodic scheduling follows its
last fallible registration. Gimbal unregisters its scheduling callback before
clearing schedules. Feedback mutexes exist before subscriptions. These changes
remain inside GZBridge's existing module; there is no general work-queue redesign.

## Consequences and limits

Delayed handlers may safely outlive the owner and reject using only their gate.
Admitted operations finish before queue/resource destruction. Shutdown can wait
for a stuck callback; no hard scheduler bound is claimed. Start/stop control is
serialized and callbacks must not synchronously stop their own admission domain.
The atomic count assumes fewer than 2^63 simultaneous entries.

GPS mathematics, RNG use, timestamp assignments, publication count, canonical
identity and bounded queue remain unchanged. Required admission/refcount overhead
also exists with observation disabled and occurs before the first callback HRT
read, outside current timing probes. No zero-perturbation claim follows. The
[repair report](../reports/m3-gps-callback-lifecycle-repair.md) records actual
native/sanitizer/Transport/build evidence and limitations. Independent acceptance
and separately authorized live provenance/overhead/qualification remain required.
