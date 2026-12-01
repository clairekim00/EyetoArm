# Handover zone lock state (E -> all), topic /central_agent/zone_lock_state (proposed). E design 4.6. DRAFT.
# Published on change and every 1 s. Proposed QoS: reliable, transient_local, depth 1 per zone.

string zone_id
string holder                    # NONE | ARM | AMR
string holder_serial             # AMR serialNumber; empty otherwise
string lease_id
int64 granted_stamp_ns           # SIM_TIME
int64 lease_until_ns             # SIM_TIME
string priority                  # ARM | AMR (AMR when any pallet is NEAR_FULL or more, E design 7)
string[] waiting                 # queued requesters in order, e.g. [AMR]
int64 publish_stamp_ns           # SIM_TIME
