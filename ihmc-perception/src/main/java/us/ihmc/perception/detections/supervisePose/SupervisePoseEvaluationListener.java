package us.ihmc.perception.detections.supervisePose;

/**
 * Evaluation-only hook into {@link SupervisePoseCommunicator}. With no listener set the communicator behaves exactly as before.
 * The frame-skip ablation uses it to count tracking failures and recoveries with and without auto reset.
 */
public interface SupervisePoseEvaluationListener
{
   /**
    * Called on every tracking frame that has a YOLO detection of the target and a tracking result,
    * also when auto reset is disabled, so failures are measured the same way in both ablation arms.
    *
    * @param distance         distance between the YOLO depth centroid and the tracked position, in meters
    * @param resetDistance    the reset distance in use, in meters
    * @param autoResetEnabled whether a distance above resetDistance re-registers the pose
    * @param resetTriggered   whether this check re-registered the pose
    */
   void onResetCheck(SupervisePoseTarget target, double distance, double resetDistance, boolean autoResetEnabled, boolean resetTriggered);

   void onStateChange(SupervisePoseTarget target, SupervisePoseCommunicator.State previousState, SupervisePoseCommunicator.State newState);
}
