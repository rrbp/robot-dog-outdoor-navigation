# One find_place result. place_id, name, approach_node_id come from places.json.
string MATCHED_EXACT_NAME="exact_name"
string MATCHED_ALIAS="alias"
string MATCHED_FUZZY="fuzzy"
string MATCHED_EMBEDDING="embedding"

string place_id
string name
bool has_approach_node          # false for grid navigation
uint16 approach_node_id
string matched_by               # one of MATCHED_*
float32 score                   # 0..1
