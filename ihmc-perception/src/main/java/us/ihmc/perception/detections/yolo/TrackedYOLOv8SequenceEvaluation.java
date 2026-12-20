package us.ihmc.perception.detections.yolo;

import org.bytedeco.opencv.global.opencv_imgcodecs;
import org.bytedeco.opencv.global.opencv_imgproc;
import org.bytedeco.opencv.opencv_core.GpuMat;
import org.bytedeco.opencv.opencv_core.Mat;
import us.ihmc.communication.ros2.sync.ROS2PeerClockOffsetEstimator;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.log.LogTools;
import us.ihmc.perception.CameraModel;
import us.ihmc.perception.RawImage;
import us.ihmc.perception.imageMessage.PixelFormat;
import us.ihmc.sensors.CameraIntrinsics;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;

/**
 * Replays one labeled sequence (raw/image/*.png, raw/depth/*.png, raw/camera_intrinsics.json) through the same
 * YOLO -> depth filter -> BoT-SORT -> Target2DTracker path as the live demos, one frame at a time with no drops.
 * Writes one JSON line per frame: final temporal targets ("targets", scored), BoT-SORT inputs after the depth filter
 * ("botsort") and raw YOLO detections ("yolo"), both diagnostic, plus the executor's processing time.
 *
 * Args: sequenceRawDirectory outputJsonl [modelName]
 * Run one sequence per JVM so the trackers start empty.
 */
public class TrackedYOLOv8SequenceEvaluation
{
   public static void main(String[] args) throws Exception
   {
      if (args.length < 2)
         throw new IllegalArgumentException("Usage: sequenceRawDirectory outputJsonl [modelName] [yoloConfidenceThreshold]");
      Path rawDirectory = Path.of(args[0]);
      Path output = Path.of(args[1]);
      String modelName = args.length > 2 ? args[2] : "best_multi_04_09_2026";
      // Optional: override YOLO's per-class confidence threshold (default: the pipeline's own). Tracker settings are unchanged.
      Float confidenceOverride = args.length > 3 ? Float.parseFloat(args[3]) : null;

      CameraIntrinsics intrinsics = readIntrinsics(rawDirectory.resolve("camera_intrinsics.json"));
      List<Path> images;
      try (Stream<Path> files = Files.list(rawDirectory.resolve("image")))
      {
         images = files.filter(path -> path.toString().endsWith(".png"))
                       .sorted((a, b) -> Long.compare(timestamp(a), timestamp(b)))
                       .toList();
      }

      ROS2Node ros2Node = new ROS2Node("tracked_yolo_sequence_evaluation");
      ROS2PeerClockOffsetEstimator clockOffsetEstimator = new ROS2PeerClockOffsetEstimator(ros2Node);
      TrackedYOLOv8DetectionExecutor executor = new TrackedYOLOv8DetectionExecutor(ros2Node, clockOffsetEstimator, () -> false);
      if (!executor.getAvailableModelNames().contains(modelName))
         throw new IllegalArgumentException("Unknown model " + modelName + "; available: " + executor.getAvailableModelNames());
      executor.disableAllModels();
      SyncedYOLOv8ModelParameters modelParameters = executor.getModelParameters().get(modelName);
      if (confidenceOverride != null)
         for (int i = 0; i < modelParameters.getConfidenceThresholds().getLength(); i++)
            modelParameters.getConfidenceThresholds().setValue(i, confidenceOverride);
      executor.applyModelParametersNow();
      LogTools.info("Evaluating {} on {} frames from {}", modelName, images.size(), rawDirectory);

      Files.createDirectories(output.toAbsolutePath().getParent());
      try (BufferedWriter writer = Files.newBufferedWriter(output))
      {
         writer.write(String.format(Locale.ROOT,
                                    "{\"type\":\"header\",\"model\":\"%s\",\"sequence\":\"%s\",\"frames\":%d,\"nms\":%s,\"confidence_thresholds\":%s,"
                                    + "\"erosion_radii\":%s,\"outlier_thresholds\":%s}%n",
                                    modelName,
                                    rawDirectory,
                                    images.size(),
                                    modelParameters.getNMSThreshold().getValue(),
                                    java.util.Arrays.toString(modelParameters.getConfidenceThresholds().getValue()),
                                    java.util.Arrays.toString(modelParameters.getErosionKernelRadii().getValue()),
                                    java.util.Arrays.toString(modelParameters.getOutlierThresholds().getValue())));

         for (int i = 0; i < images.size(); i++)
         {
            Path imagePath = images.get(i);
            Path depthPath = rawDirectory.resolve("depth").resolve(imagePath.getFileName());
            long stampNanos = timestamp(imagePath);
            Instant acquisitionTime = Instant.ofEpochSecond(0, stampNanos);

            RawImage color = loadColor(imagePath, intrinsics, acquisitionTime, i);
            RawImage depth = loadDepth(depthPath, intrinsics, acquisitionTime, i);

            TrackedYOLOv8DetectionExecutor.EvaluationFrame frame;
            try
            {
               frame = executor.runForEvaluation(modelName, color, depth).get(60, TimeUnit.SECONDS);
            }
            finally
            {
               color.release();
               depth.release();
            }

            StringBuilder line = new StringBuilder();
            line.append(String.format(Locale.ROOT,
                                      "{\"type\":\"frame\",\"index\":%d,\"image\":\"%s\",\"timestamp_ns\":%d,\"processing_ms\":%.4f,\"targets\":[",
                                      i,
                                      imagePath.getFileName(),
                                      stampNanos,
                                      frame.processingMilliseconds()));
            appendTargets(line, frame.targets());
            line.append("],\"botsort\":[");
            appendTargets(line, frame.trackedDetections());
            line.append("],\"yolo\":[");
            appendTargets(line, frame.yoloDetections());
            line.append("]}");
            writer.write(line.toString());
            writer.newLine();

            if (i % 100 == 0)
               LogTools.info("{}/{} frames, {} ms", i, images.size(), String.format(Locale.ROOT, "%.2f", frame.processingMilliseconds()));
         }
      }

      LogTools.info("Wrote {}", output);
      executor.destroy();
      ros2Node.close();
      System.exit(0);
   }

   private static void appendTargets(StringBuilder line, List<TrackedYOLOv8DetectionExecutor.EvaluationTarget> targets)
   {
      for (int t = 0; t < targets.size(); t++)
      {
         TrackedYOLOv8DetectionExecutor.EvaluationTarget target = targets.get(t);
         if (t > 0)
            line.append(',');
         line.append(String.format(Locale.ROOT,
                                   "{\"target_id\":%d,\"botsort_id\":%d,\"class\":\"%s\",\"score\":%.5f,\"box\":[%.2f,%.2f,%.2f,%.2f]}",
                                   target.targetId(),
                                   target.botSortId(),
                                   target.objectClass(),
                                   target.score(),
                                   target.x1(),
                                   target.y1(),
                                   target.x2(),
                                   target.y2()));
      }
   }

   private static long timestamp(Path imagePath)
   {
      String name = imagePath.getFileName().toString();
      return Long.parseLong(name.substring(0, name.lastIndexOf('.')));
   }

   private static RawImage loadColor(Path path, CameraIntrinsics intrinsics, Instant time, long sequence)
   {
      Mat bgr = opencv_imgcodecs.imread(path.toString(), opencv_imgcodecs.IMREAD_COLOR);
      if (bgr.empty())
         throw new IllegalStateException("Could not read " + path);
      Mat bgra = new Mat();
      opencv_imgproc.cvtColor(bgr, bgra, opencv_imgproc.COLOR_BGR2BGRA); // ZED delivers BGRA8 on the GPU
      bgr.close();
      GpuMat gpu = new GpuMat();
      gpu.upload(bgra);
      bgra.close();
      return new RawImage(null, gpu, PixelFormat.BGRA8, intrinsics, CameraModel.PINHOLE, new RigidBodyTransform(), time, sequence, 1.0f);
   }

   private static RawImage loadDepth(Path path, CameraIntrinsics intrinsics, Instant time, long sequence)
   {
      Mat depth = opencv_imgcodecs.imread(path.toString(), opencv_imgcodecs.IMREAD_UNCHANGED);
      if (depth.empty() || depth.depth() != org.bytedeco.opencv.global.opencv_core.CV_16U)
         throw new IllegalStateException("Expected uint16 millimeter depth at " + path);
      GpuMat gpu = new GpuMat();
      gpu.upload(depth);
      depth.close();
      return new RawImage(null, gpu, PixelFormat.GRAY16, intrinsics, CameraModel.PINHOLE, new RigidBodyTransform(), time, sequence, 0.001f);
   }

   private static CameraIntrinsics readIntrinsics(Path json) throws IOException
   {
      String text = Files.readString(json);
      return new CameraIntrinsics((int) number(text, "height"),
                                  (int) number(text, "width"),
                                  number(text, "fx"),
                                  number(text, "fy"),
                                  number(text, "cx"),
                                  number(text, "cy"));
   }

   private static double number(String json, String key)
   {
      Matcher matcher = Pattern.compile("\"" + key + "\"\\s*:\\s*([-0-9.eE+]+)").matcher(json);
      if (!matcher.find())
         throw new IllegalArgumentException("Missing " + key + " in camera intrinsics");
      return Double.parseDouble(matcher.group(1));
   }
}
