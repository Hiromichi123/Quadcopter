# Versioned event stream. sequence starts at 1 per run. completed counts whole JSON steps.
uint8 version
builtin_interfaces/Time stamp
string run_id
string task_id
uint64 sequence
uint32 completed
uint32 total
string step_id
string phase
string code
string message
bool needs_decision
string details_json
