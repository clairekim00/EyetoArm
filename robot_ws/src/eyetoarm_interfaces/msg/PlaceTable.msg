# Current place table (E -> A/B/D), topic /central_agent/place_table (proposed). E design 4.7, EX-01. DRAFT.
# generation += 1 only when an ACTIVE pallet changes. Re-published every 1 s with the same generation;
# a receiver that gets nothing for 3 s treats the table as stale (arm takes no new goals).
# Proposed QoS: reliable, transient_local, depth 1.

uint64 generation
int64 issued_stamp_ns            # SIM_TIME of this generation's first issue
int64 publish_stamp_ns           # SIM_TIME of this publish (staleness check)
PlaceTableEntry[] entries        # always one per part class: BOLT_A, BOLT_B, NUT
