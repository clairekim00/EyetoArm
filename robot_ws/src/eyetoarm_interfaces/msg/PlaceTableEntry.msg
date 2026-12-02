# One part class row of the place table (E -> A/B/D). E design 4.7, collab request EX-01 (A reply). DRAFT.
# One pallet holds one bin (plan v2.5), so each part class has its own bin and its own generation.
# An entry with active = false means there is no active bin for this class (pallet swap in progress);
# bin fields are then empty and the arm takes no new goals of this class (same as set_sort_plan HOLD).

string part_class                # BOLT_A | BOLT_B | NUT
bool active                      # false: no active bin right now
int64 generation                 # per part class; += 1 only when this class's active bin changes. int64 like the other generations and run_epoch (12/2 agenda 6)
string bin_id                    # <pallet_id>/<gazebo bin model>, e.g. P1/sort_bin_bolt_a
string pallet_id                 # e.g. P1
string slot_id                   # D slot list id, e.g. CELL_BOLT_A
string color                     # blue | green | orange (plan 2.8.3)
