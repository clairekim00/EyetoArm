# One bin on a pallet in the E pallet registry (E -> screen, inside PalletInfo.bins). E design 4.4. DRAFT.
# The screen reads counts from here, not from the C BinCount topic (proposal EC-03).

string bin_id                    # <pallet_id>/<gazebo bin model>
string part_class                # BOLT_A | BOLT_B | NUT
string color                     # blue | green | orange
uint32 count                     # last C BinCount value (cumulative since this bin became active)
int64 count_seq                  # last applied BinCount seq (int64 like BinCount.seq)
int64 place_table_generation     # generation of this class when the bin was active (int64, 12/2 agenda 6)
uint32 max_count                 # "full": dashboard setting per part class, default 10 (plan v2.5)
uint32 near_full_count           # "near full": from owner D (until then E uses max_count - 3)
string fill                      # NORMAL | NEAR_FULL | FULL
