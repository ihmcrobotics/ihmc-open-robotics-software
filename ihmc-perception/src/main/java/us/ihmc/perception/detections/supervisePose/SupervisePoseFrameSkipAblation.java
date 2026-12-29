package us.ihmc.perception.detections.supervisePose;

import us.ihmc.log.LogTools;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Locale;

/**
 * Evaluation only: the frame-skip ablation for SupervisePose failure recovery.
 * <p>
 * A robot's SupervisePose demo replays one paper sequence from its SVO, between {@code startFrame} and {@code endFrame},
 * and hands only every {@code stride}-th SVO frame to YOLO and FoundationPose (30 fps / 15 = 2 fps). The two arms differ only in auto reset:
 * <ul>
 *    <li>{@link Mode#FOUNDATIONPOSE}: auto reset off. The reset check still measures the distance, but never re-registers.</li>
 *    <li>{@link Mode#SUPERVISEPOSE}: auto reset on, as in the paper.</li>
 * </ul>
 * A failure starts at the first reset check whose YOLO-to-tracked distance is above the instance's reset distance.
 * It ends in a recovery at the next check back within the reset distance. Counting starts at {@code startFrame};
 * the frames before it, at full rate, let the mesh selector pick the instance and FoundationPose register.
 * If playback reaches {@code startFrame} before FoundationPose is tracking, the warm-up is replayed until it is.
 * Writes events.jsonl and summary.json to the output directory.
 */
public class SupervisePoseFrameSkipAblation implements SupervisePoseEvaluationListener
{
   public enum Mode
   {
      FOUNDATIONPOSE, SUPERVISEPOSE;

      public boolean autoResetEnabled()
      {
         return this == SUPERVISEPOSE;
      }
   }

   private final String sequence;
   private final Mode mode;
   private final int warmupStartFrame;
   private final int startFrame;
   private final int endFrame;
   private final int stride;
   private final Path outputDirectory;
   private final BufferedWriter eventWriter;

   private int lastPosition = -1;
   private int lastAcceptedPosition = -1;
   private volatile int currentPosition = -1;
   private volatile boolean finished = false;

   private int processedFrames = 0;
   private int resetChecks = 0;
   private int checksInFailure = 0;
   private int failures = 0;
   private int recoveries = 0;
   private int resetsTriggered = 0;
   private int reRegistrations = 0;
   private boolean inFailure = false;
   private volatile boolean trackingStarted = false;
   private int rewinds = 0;
   private volatile String trackedTarget = null;
   private int failureStartFrame = -1;
   private long framesToRecoverSum = 0;
   private double maxDistance = 0.0;

   /**
    * @param warmupFrames full-rate SVO frames played before {@code startFrame}, not counted
    */
   public SupervisePoseFrameSkipAblation(String sequence, Mode mode, int startFrame, int endFrame, int stride, int warmupFrames, Path outputDirectory)
   {
      this.sequence = sequence;
      this.mode = mode;
      this.startFrame = startFrame;
      this.endFrame = endFrame;
      this.stride = stride;
      this.warmupStartFrame = Math.max(0, startFrame - warmupFrames);
      this.outputDirectory = outputDirectory;

      try
      {
         Files.createDirectories(outputDirectory);
         eventWriter = Files.newBufferedWriter(outputDirectory.resolve("events.jsonl"));
      }
      catch (IOException exception)
      {
         throw new RuntimeException(exception);
      }

      LogTools.info(String.format(Locale.ROOT, "Frame-skip ablation: %s mode=%s SVO frames [%d, %d] stride=%d warmup from %d -> %s",
                                  sequence, mode, startFrame, endFrame, stride, warmupStartFrame, outputDirectory));
   }

   /** SVO frame to seek to before playback starts. */
   public int getPlaybackStartFrame()
   {
      return warmupStartFrame;
   }

   public Mode getMode()
   {
      return mode;
   }

   /**
    * The sequence's own instance (door_lever_2). In ablation mode the demo reports it as the mesh selector's choice,
    * so FoundationPose tracks the right mesh and the counts reflect tracking alone, not mesh selection.
    */
   public String getInstance()
   {
      return sequence;
   }

   /** The sequence's object category (bottle_1 -> bottle). The demo considers only YOLO detections of this class, as in the paper runs. */
   public String getCategory()
   {
      return sequence.replaceAll("_\\d+$", "");
   }

   public boolean isFinished()
   {
      return finished;
   }

   /**
    * Call right after each grab, before {@link #acceptFrame}. True when playback reached the window before FoundationPose started tracking:
    * the caller then seeks back to {@link #getPlaybackStartFrame()} and skips the frame.
    */
   public synchronized boolean rewindIfNotTracking(int svoPosition)
   {
      if (finished || trackingStarted || svoPosition < startFrame)
         return false;

      rewinds++;
      lastPosition = -1;
      currentPosition = -1;
      LogTools.info(String.format(Locale.ROOT, "Frame-skip ablation: not tracking yet at SVO frame %d, replaying the warm-up from %d (rewind %d)",
                                  svoPosition, warmupStartFrame, rewinds));
      return true;
   }

   /**
    * Call right after each grab with the SVO position. Returns false for frames the pipeline must skip.
    * Once playback passes {@code endFrame} or wraps to the start, writes the summary and returns false from then on.
    */
   public synchronized boolean acceptFrame(int svoPosition)
   {
      if (finished)
         return false;

      boolean wrapped = lastPosition >= 0 && svoPosition < lastPosition;
      lastPosition = svoPosition;

      if (wrapped || svoPosition > endFrame)
      {
         finish(wrapped ? "svo_wrapped" : "end_frame");
         return false;
      }

      currentPosition = svoPosition;

      if (svoPosition < startFrame)
         return true; // warm-up at full rate

      if (lastAcceptedPosition >= 0 && svoPosition - lastAcceptedPosition < stride)
         return false;

      lastAcceptedPosition = svoPosition;
      processedFrames++;
      return true;
   }

   /** Call every processed frame before the reset check: keeps auto reset in this arm's setting even if a UI changes it. */
   public void configure(SupervisePoseCommunicator communicator)
   {
      communicator.setEvaluationListener(this);
      communicator.enableAutoReset(mode.autoResetEnabled());
   }

   private boolean counting()
   {
      return !finished && currentPosition >= startFrame;
   }

   @Override
   public synchronized void onResetCheck(SupervisePoseTarget target, double distance, double resetDistance, boolean autoResetEnabled, boolean resetTriggered)
   {
      if (!counting())
         return;

      resetChecks++;
      maxDistance = Math.max(maxDistance, distance);
      boolean failed = distance > resetDistance;
      String event = "check";

      if (failed && !inFailure)
      {
         inFailure = true;
         failures++;
         failureStartFrame = currentPosition;
         event = "failure";
      }
      else if (!failed && inFailure)
      {
         inFailure = false;
         recoveries++;
         framesToRecoverSum += currentPosition - failureStartFrame;
         event = "recovery";
      }

      if (inFailure)
         checksInFailure++;
      if (resetTriggered)
         resetsTriggered++;

      writeEvent(String.format(Locale.ROOT,
                               "{\"event\":\"%s\",\"svo_frame\":%d,\"target\":\"%s\",\"distance\":%.4f,\"reset_distance\":%.4f,\"auto_reset\":%b,\"reset_triggered\":%b}",
                               event, currentPosition, target.key(), distance, resetDistance, autoResetEnabled, resetTriggered));
   }

   @Override
   public synchronized void onStateChange(SupervisePoseTarget target, SupervisePoseCommunicator.State previousState, SupervisePoseCommunicator.State newState)
   {
      trackedTarget = target.key();
      if (newState == SupervisePoseCommunicator.State.TRACKING)
      {
         if (trackingStarted && counting())
            reRegistrations++;
         trackingStarted = true;
      }

      if (!finished)
         writeEvent(String.format(Locale.ROOT, "{\"event\":\"state\",\"svo_frame\":%d,\"target\":\"%s\",\"from\":\"%s\",\"to\":\"%s\",\"counting\":%b}",
                                  currentPosition, target.key(), previousState, newState, counting()));
   }

   private void writeEvent(String json)
   {
      try
      {
         eventWriter.write(json);
         eventWriter.newLine();
         eventWriter.flush();
      }
      catch (IOException exception)
      {
         LogTools.error("Failed to write ablation event", exception);
      }
   }

   private synchronized void finish(String reason)
   {
      if (finished)
         return;
      finished = true;

      String summary = String.format(Locale.ROOT,
                                     """
                                     {
                                       "sequence": "%s",
                                       "mode": "%s",
                                       "auto_reset": %b,
                                       "svo_start_frame": %d,
                                       "svo_end_frame": %d,
                                       "stride": %d,
                                       "stop_reason": "%s",
                                       "tracked_target": %s,
                                       "tracking_started": %b,
                                       "warmup_rewinds": %d,
                                       "processed_frames": %d,
                                       "reset_checks": %d,
                                       "failures": %d,
                                       "recoveries": %d,
                                       "unrecovered_at_end": %b,
                                       "resets_triggered": %d,
                                       "re_registrations": %d,
                                       "checks_in_failure": %d,
                                       "mean_svo_frames_to_recover": %s,
                                       "max_distance_m": %.4f
                                     }
                                     """,
                                     sequence, mode, mode.autoResetEnabled(), startFrame, endFrame, stride, reason, trackedTarget == null ? "null" : "\"" + trackedTarget + "\"", trackingStarted, rewinds, processedFrames,
                                     resetChecks, failures, recoveries, inFailure, resetsTriggered, reRegistrations, checksInFailure,
                                     recoveries == 0 ? "null" : String.format(Locale.ROOT, "%.1f", (double) framesToRecoverSum / recoveries), maxDistance);
      try
      {
         eventWriter.close();
         Files.writeString(outputDirectory.resolve("summary.json"), summary);
      }
      catch (IOException exception)
      {
         LogTools.error("Failed to write ablation summary", exception);
      }

      LogTools.info(String.format(Locale.ROOT, "Frame-skip ablation finished (%s): %s %s failures=%d recoveries=%d resets=%d -> %s",
                                  reason, sequence, mode, failures, recoveries, resetsTriggered, outputDirectory));
   }
}
