# One part class row of the place table (E -> A/B/D). E design 4.7, collab request EX-01 (A reply). DRAFT.
# Generations are per part class. A bolt pallet carries the BOLT_A and BOLT_B bins (12/2 team meeting), so a
# pallet swap moves both bolt entries to the standby pallet at once (both generations += 1); NUT is separate.
# An entry with active = false means there is no active bin for this class (pallet swap in progress);
# bin fields are then empty and the arm takes no new goals of this class (same as set_sort_plan HOLD).

string part_class                # BOLT_A | BOLT_B | NUT
bool active                      # false: no active bin right now
int64 generation                 # per part class; += 1 only when this class's active bin changes. int64 like the other generations and run_epoch (12/2 agenda 6)
string bin_id                    # <pallet_id>/<gazebo bin model>, e.g. P1/sort_bin_bolt_a
string pallet_id                 # e.g. P1
string slot_id                   # D layout.yaml slot id, e.g. CELL_1
string color                     # blue | green | orange (plan 2.8.3)
