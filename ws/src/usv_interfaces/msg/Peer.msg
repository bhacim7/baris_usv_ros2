# The other boat, as its telemetry says (RoboBoat 2027 step 12): telemetry_bridge publishes
# one on `peers` for every new packet it hears from another boat, on either link.
std_msgs/Header header              # when it was heard
uint8 number                        # its number on the GCS link (boat profile)
string name                         # its name (also its namespace)
string link                         # the link that brought it: udp or rfd
float64 latitude
float64 longitude
float32 heading_deg
string task                         # what it does now
string[] tasks_done                 # what it has finished with (done or skipped), in order
string[] task_queue                 # what it still has to do
string[] found                      # where it found a task and began it: 'task@lat,lon'
