# One bin in the E pallet registry (E -> screen, inside PalletInfo). E design 4.4. DRAFT.
# The screen reads counts from here, not from the C per-bin topic (proposal EC-03).

string bin_id                    # <pallet_id>/<gazebo bin model>
string part_class                # BOLT_A | BOLT_B | NUT
string color                     # blue | green | orange
uint32 count
uint64 count_seq                 # last applied C count seq
uint32 near_full_count           # threshold from D (NUT default full = 10, team meeting 2026-12-01)
uint32 full_count
string fill                      # NORMAL | NEAR_FULL | FULL
