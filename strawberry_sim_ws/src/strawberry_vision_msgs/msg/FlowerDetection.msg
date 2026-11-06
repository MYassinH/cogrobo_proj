# One strawberry blossom estimated from the head RGB-D camera.
#
# Frame convention (all poses are in header.frame_id, normally "world"):
#   contact_pose.position     contact point = blossom centre on the petal plane
#   contact_pose +Z axis      facing direction, out of the blossom toward free space
#   contact_pose +X axis      horizontal (roll about +Z is arbitrary for a round flower)
#   approach_direction        unit vector the tool tip should move along to touch the
#                             centre; equals -Z of contact_pose
#   standoff_pose             contact_pose moved standoff_distance along +Z; the
#                             pre-contact waypoint for the haptic guidance
# From one view the visible face is the one toward the camera, so +Z points to the
# camera side. A blossom seen from behind gets a flipped normal.

std_msgs/Header header

int32 id                        # stable track id; -1 for an untracked single-frame detection
string stage                    # "open" (only class in the current world)
float32 confidence              # detector confidence, 0..1
float32 pose_quality            # plane-fit quality, 0..1 (points, planarity, viewing angle)

geometry_msgs/Pose contact_pose
geometry_msgs/Pose standoff_pose
geometry_msgs/Vector3 approach_direction
float32 standoff_distance       # m

float32 diameter                # visible blossom diameter, m
float32 distance_to_camera      # m
int32 num_points                # depth points used for the plane fit
int32 blocking_points           # depth points inside the approach cylinder (0 = clear)

sensor_msgs/RegionOfInterest roi   # box in the last image where it was seen
int32 hits                      # frames in which the track was matched
float64 last_seen               # seconds (header clock) when last matched

# Filled by the target selector
float32 score                   # suitability, 0..1
int8 REACHABLE_UNKNOWN = -1
int8 REACHABLE_NO = 0
int8 REACHABLE_YES = 1
int8 reachable
