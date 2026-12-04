# One pallet in the E pallet registry (E -> screen, inside AgentStatus). E design 4.4. DRAFT.
# 12/2 team meeting (A design 12.3): one pallet carries two bins, BOLT_A and BOLT_B. When any bin is full the
# whole pallet is swapped (the less full bin leaves too). The nut bin is not transported (N3); it stays in the
# nut cell and is shown as a one-bin pallet there. Changed 2026-12-04 from "one pallet = one bin" (part_class, bin).

string pallet_id
string state                     # EMPTY_READY | STAGED | ACTIVE | FULL_WAITING | IN_TRANSIT | AT_DRAIN | EMPTIED
                                 # STAGED in a cell = the standby pallet next to the active one
string slot_id                   # current slot (D layout.yaml name); empty while on a robot
string on_robot_serial           # set while IN_TRANSIT
string fill                      # fullest bin: NORMAL | NEAR_FULL | FULL
BinInfo[] bins                   # BOLT_A, BOLT_B (nut cell: NUT)
