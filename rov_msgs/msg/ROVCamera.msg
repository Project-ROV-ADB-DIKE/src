#Camera metadata + detection results.
#One message is used both for plain camera mode and for AUV mode:
#  mode="camera" -> detection_active=false, detections=[]
#  mode="auv"    -> detection_active=true, detections filled by the detector
std_msgs/Header header

string mode             #"camera" | "auv"
bool detection_active   #false while the camera node runs without a detector
string detector         #"classical" | "yolo:<model file>" (for mission logs)

#Image metadata of the frame these detections come from
uint32 image_width
uint32 image_height
float32 fps
string encoding         #"bgr8"

#Empty array = nothing detected in this frame
ROVDetection[] detections
