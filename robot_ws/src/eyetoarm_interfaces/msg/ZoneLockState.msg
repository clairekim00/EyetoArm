# Handover zone lock state (E -> all), topic /central_agent/zone_lock_state (proposed). E design 4.6, EX-01. DRAFT.
# Published on change and every 1 s. Proposed QoS: reliable, transient_local, depth 1 per zone.
# The arm holds the lease by renewing it (ZoneLock ACQUIRE with its lease_id). When handover_requested is
# true the arm finishes the part in hand, goes HOME (outside the zone), releases, and takes no new goals
# until it is granted again. The AMR adapter acquires and releases per VDA node.

string zone_id
string holder                    # NONE | ARM | AMR
string holder_serial             # AMR serialNumber; empty otherwise
string lease_id
int64 granted_stamp_ns           # SIM_TIME
int64 lease_until_ns             # SIM_TIME
string priority                  # ARM | AMR (AMR when any pallet is NEAR_FULL or more, E design 7)
bool handover_requested          # E asks the current holder (arm) to finish and release
string handover_to               # who is waiting for the handover: AMR | ARM; empty if none
string[] waiting                 # queued requesters in order, e.g. [AMR]
int64 publish_stamp_ns           # SIM_TIME
