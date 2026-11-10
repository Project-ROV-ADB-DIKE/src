#One detected object.
#Timestamp and frame_id come from the parent ROVCamera.header, so they are
#not repeated here.
string class_id         #"gate" now; final round: "flare", "bin", ...

#Bounding box in pixels of the camera image
float32 bbox_w
float32 bbox_h
float32 center_x        #0..image_width-1
float32 center_y        #0..image_height-1

#Horizontal error against the image center.
#error_x = center_x - image_width/2
#error_x > 0 means the object is to the RIGHT of the image center,
#which matches the ROVControl convention (yaw + = turn right / CW).
float32 error_x
float32 error_x_norm    #error_x / (image_width/2), range -1..1

#1.0 for the classical (HSV) detector, confidence for YOLO
float32 score
