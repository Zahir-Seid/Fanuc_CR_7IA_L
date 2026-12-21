# Result of inspecting one PCB.
string board_id

# 0 = PASS, 1 = DEFECTIVE, 2 = REVIEW (uncertain)
uint8 verdict
uint8 VERDICT_PASS=0
uint8 VERDICT_DEFECTIVE=1
uint8 VERDICT_REVIEW=2

float32 confidence        # 0..1
string defect_type        # e.g. "missing_pad", "solder_bridge" or "" if none
geometry_msgs/Point defect_location  # normalized image coordinates [0,1]
string report             # human-readable summary

# Optional per-detection boxes (YOLO backend), normalized image coordinates.
# detection_boxes is flattened x0, y0, x1, y1 per detection.
string[] detection_labels
float32[] detection_confidences
float32[] detection_boxes
