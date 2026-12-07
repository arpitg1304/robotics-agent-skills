# Perception for code policies on real stacks

The pipeline is the same; each stage gets a real component with its own way of being wrong.

| Stage | Typical components | Failure modes to design for |
| --- | --- | --- |
| Detect by text | Open-vocabulary detectors (Grounding DINO, OWL-family, YOLO-World) | Always returns something: threshold the score and verify. Weak on relations ("the top shelf", "the left one") and on parts ("the ring of the wrench"): resolve those with geometry after detection. |
| Segment | Promptable segmenters (SAM family) from a box, point or text | Over- or under-segmentation; masks that include the shadow or the support surface. Check mask area and shape against the part. |
| Depth | Stereo or structured-light RGB-D, learned stereo | Holes on shiny, dark or transparent surfaces; flying pixels at edges; noise growing with distance. Erode masks, use medians, reject estimates built on too few valid pixels. |
| Calibration | Intrinsics from the driver; hand-eye or fixed extrinsics | A bumped camera gives a constant offset in everything. Re-check a known point at the start of a session. |
| Pose | Model-based pose estimators (FoundationPose and similar) | Need a mesh or reference views and a first-frame mask; symmetric objects have ambiguous yaw. |
| Tracking | Point or mask trackers (CoTracker, SAM-family video modes) | Drift under occlusion and fast motion; re-detect rather than trust a long track. |

## From a mask to a grasp target

1. Mask plus depth to points in the camera frame, then to the world or robot base frame.
2. Remove robot points (from the robot's own geometry and joint state) and outliers.
3. Fit what the grasp needs: a top face and its centre for a top-down grasp, an oriented
   bounding box for a grasp across the narrow side, a line or plane for handles and edges.
4. Check reachability and the gripper's opening against the fitted width before moving.
5. For anything beyond boxes, a grasp-synthesis model can propose grasps from the points;
   filter its proposals by reachability and collisions, and still verify the grasp afterwards.

## What stays the same

- A lookup can fail; the policy has an exit for that.
- Estimates are claimed and re-measured after anything moves the object.
- Feedback to the agent about perception is text and numbers (which object, where, how sure,
  how many valid pixels), not raw images: evaluations of agent-written robot code report that
  raw images in the model's context hurt, and descriptions of what changed help.
- A vision-language model's yes/no about success is advisory. Judges of this kind are
  unreliable when success depends on contact; prefer a geometric check on a fresh estimate.

## ROS 2 notes

Use the image's `header.stamp` and `frame_id` with TF to transform points (not "latest"
transforms), synchronise RGB and depth by timestamp, and read intrinsics from `CameraInfo`.
See the `robot-perception` skill for pipelines, calibration and point-cloud processing.
