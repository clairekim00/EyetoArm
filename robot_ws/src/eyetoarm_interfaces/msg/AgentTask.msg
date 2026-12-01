# One E task = one VDA order (E -> screen, inside AgentStatus). E design 5.1 and 5.2. DRAFT.

string task_id
string kind                      # MOVE_PALLET | CHARGE | GO_TO
string plan_id                   # pallet swap plan this task belongs to; empty if none
uint8 priority                   # 0 (P0, highest) .. 6 (P6), E design 6.2
string robot_serial              # empty while unassigned
string pallet_id                 # MOVE_PALLET only
string from_slot
string to_slot
bool needs_zone_lock
string state                     # PENDING | ASSIGNED | WAIT_LOCK | DISPATCHED | RUNNING | SUCCEEDED | FAILED | BLOCKED | CANCELED
string order_id                  # VDA orderId of the current attempt (new per retry)
uint32 order_update_id
uint32 attempts
uint32 max_attempts
string fail_reason               # empty unless FAILED / BLOCKED
int64 created_stamp_ns           # SIM_TIME; 0 = not yet
int64 dispatched_stamp_ns
int64 finished_stamp_ns
