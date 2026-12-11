# One object found by the perception pipeline
string label                   # class: "red", later "can", "box", ...
bool ok true                   # quality check: true = good, false = defect
float32 confidence             # 0..1 (1.0 for color detection)
geometry_msgs/Point position   # object center in world frame, m
float32 yaw                    # rotation around Z, rad
