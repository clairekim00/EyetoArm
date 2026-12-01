# One pallet in the E pallet registry (E -> screen, inside AgentStatus). E design 4.4. DRAFT.
# One pallet holds exactly one bin (plan v2.5), so the pallet's fill is its bin's fill.

string pallet_id
string part_class                # BOLT_A | BOLT_B | NUT
string state                     # EMPTY_READY | STAGED | ACTIVE | FULL_WAITING | IN_TRANSIT | AT_DRAIN | EMPTIED
string slot_id                   # current slot; empty while on a robot
string on_robot_serial           # set while IN_TRANSIT
BinInfo bin
