# Current place table (E -> A/B/D), topic /central_agent/place_table (proposed). E design 4.7, EX-01. DRAFT.
# Generations are per part class (PlaceTableEntry.generation, plan v2.5 2.8.3); there is no table-wide generation.
# Re-published every 1 s even without changes; a receiver that gets nothing for 3 s treats the table as
# stale (arm takes no new goals). 1 s / 3 s are decided at the 12/2 contract meeting.
# Proposed QoS: reliable, transient_local, depth 1.

int64 publish_stamp_ns           # SIM_TIME of this publish (staleness check)
PlaceTableEntry[] entries        # always one per part class: BOLT_A, BOLT_B, NUT
