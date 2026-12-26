# The world map: everything seen since power-on (mapper, /usv/map)
std_msgs/Header header
float64 origin_latitude             # map origin = first GPS fix
float64 origin_longitude
Landmark[] landmarks
# How far the GPS is off the map now (the mapper's D8, 0 without it): a landmark is at its
# east_m / north_m plus this for the boat's own fix. Last, so that older recordings still read
float32 drift_east_m
float32 drift_north_m
