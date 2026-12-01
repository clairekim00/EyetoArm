# One part class row of the place table (E -> A/B/D). E design 4.7, collab request EX-01. DRAFT.
# An entry with active = false means there is no active bin for this class (pallet swap in progress);
# the other fields are then empty and the arm must not place this class (handling: sort plan change contract).

string part_class                # BOLT_A | BOLT_B | NUT
bool active                      # false: no active bin right now
string bin_id                    # <pallet_id>/<gazebo bin model>, e.g. P1/sort_bin_bolt_a
string pallet_id                 # e.g. P1
string slot_id                   # D slot list id, e.g. CELL_BOLT
string color                     # blue | green | orange (plan 2.8.3)
