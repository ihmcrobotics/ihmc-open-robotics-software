package us.ihmc.rdx.ui.graphics.ros2;

import com.badlogic.gdx.graphics.g3d.Renderable;
import com.badlogic.gdx.utils.Array;
import com.badlogic.gdx.utils.Pool;
import imgui.ImGui;
import imgui.type.ImBoolean;
import org.bytedeco.javacpp.DoublePointer;
import org.bytedeco.opencv.global.opencv_core;
import org.bytedeco.opencv.global.opencv_imgproc;
import org.bytedeco.opencv.opencv_core.Mat;
import org.bytedeco.opencv.opencv_core.Point;
import perception_msgs.ChunkMessage;
import perception_msgs.HeightMapMessage;
import perception_msgs.TerrainMapMessage;
import us.ihmc.commons.time.Stopwatch;
import us.ihmc.communication.PerceptionAPI;
import us.ihmc.communication.ros2.ROS2Heartbeat;
import us.ihmc.communication.ros2.ROS2PublisherMap;
import us.ihmc.jros2.ROS2Node;
import us.ihmc.jros2.ROS2Topic;
import us.ihmc.perception.comms.PerceptionComms;
import us.ihmc.perception.gpuMapping.HeightMapData;
import us.ihmc.perception.gpuMapping.HeightMapMessageTools;
import us.ihmc.perception.gpuMapping.HeightMapParameters;
import us.ihmc.perception.gpuMapping.HeightMapTools;
import us.ihmc.perception.gpuMapping.TerrainMapData;
import us.ihmc.perception.gpuMapping.TerrainMapMessageTools;
import us.ihmc.perception.imageMessage.PixelFormat;
import us.ihmc.rdx.imgui.ImGuiUniqueLabelMap;
import us.ihmc.rdx.sceneManager.RDXSceneLevel;
import us.ihmc.rdx.ui.ImGuiRemoteROS2StoredPropertySet;
import us.ihmc.rdx.ui.graphics.RDXChunkedMapRenderer;
import us.ihmc.rdx.ui.graphics.RDXHeightMapRenderer;
import us.ihmc.rdx.ui.graphics.RDXImageVisualizer;
import us.ihmc.tools.thread.MissingThreadTools;
import us.ihmc.tools.thread.ResettableExceptionHandlingExecutorService;

import java.nio.FloatBuffer;
import java.util.List;
import java.util.Set;

public class RDXROS2HeightMapVisualizer extends RDXROS2MultiTopicVisualizer
{
   private final ImGuiUniqueLabelMap labels = new ImGuiUniqueLabelMap(getClass());
   private final ResettableExceptionHandlingExecutorService executorService;
   private final RDXImageVisualizer heightMapImageVisualizer = new RDXImageVisualizer("Height Map Image", "Height Map Image Panel", true);
   private final RDXHeightMapRenderer heightMapRenderer = new RDXHeightMapRenderer();
   private final RDXChunkedMapRenderer chunkedMapRenderer;
   private final ImBoolean requestChunkMap = new ImBoolean(false);
   private final ImBoolean requestHeightMap = new ImBoolean(false);
   private final ImBoolean requestTerrainMap = new ImBoolean(false);
   private final ImBoolean requestHeightMapController = new ImBoolean(false);
   private final ImBoolean enableChunkedMapRenderer = new ImBoolean(false);
   private final ImBoolean enableHeightMapRenderer = new ImBoolean(true);
   private final ImBoolean colorBasedOnTraversability = new ImBoolean(false);
   private final Stopwatch stopwatch = new Stopwatch();
   private ROS2Node ros2Node;
   private ROS2PublisherMap publisherMap;
   private ROS2Heartbeat chunkMapRequestHeartbeat;
   private ROS2Heartbeat heightMapRequestHeartbeat;
   private ROS2Heartbeat terrainMapRequestHeartbeat;
   private ROS2Heartbeat heightMapControllerRequestHeartbeat;
   private ImGuiRemoteROS2StoredPropertySet heightMapParameterTuner;
   private Mat heightMap;
   private Mat traversabilityScore;
   private HeightMapData latestHeightMapData;
   private TerrainMapData latestTerrainMapData;
   private int cellsPerAxisOfChunks;
   private ROS2Topic<HeightMapMessage> heightMapTopic = PerceptionAPI.HEIGHT_MAP_MESSAGE;
   private ROS2Topic<TerrainMapMessage> terrainMapTopic = PerceptionAPI.TERRAIN_MAP_MESSAGE;

   public RDXROS2HeightMapVisualizer(String title)
   {
      super(title);

      chunkedMapRenderer = new RDXChunkedMapRenderer();

      executorService = MissingThreadTools.newSingleThreadExecutor("Height Map Visualizer Subscription", true, 1);
   }

   public RDXROS2HeightMapVisualizer(String title,
                                     ROS2Topic<HeightMapMessage> heightMapTopic,
                                     ROS2Topic<TerrainMapMessage> terrainMapTopic)
   {
      this(title);
      this.heightMapTopic = heightMapTopic;
      this.terrainMapTopic = terrainMapTopic;
   }

   @Override
   public List<ROS2Topic<?>> getTopics()
   {
      return List.of(heightMapTopic);
   }

   public void setupForImageMessage(ROS2Node ros2Node)
   {
      this.ros2Node = ros2Node;
      this.publisherMap = new ROS2PublisherMap(ros2Node);
      ros2Node.createSubscriptionSampler(heightMapTopic, this::acceptHeightMapMessage);
      ros2Node.createSubscriptionSampler(terrainMapTopic, this::acceptTerrainMapMessage);
   }

   public void setupForChunkMessage(ROS2Node ros2Node)
   {
      this.ros2Node = ros2Node;
      this.publisherMap = new ROS2PublisherMap(ros2Node);
      ros2Node.createSubscriptionSampler(PerceptionAPI.CHUNK, sample -> acceptChunkMessage(sample));
   }

   public void acceptChunkMessage(ChunkMessage chunkMessage)
   {
      if (enableChunkedMapRenderer.get())
      {
         cellsPerAxisOfChunks = chunkMessage.getCellsPerAxis();
         chunkedMapRenderer.addHeightMap(chunkMessage, chunkMessage.getHashCodeOfChunk());
      }
   }

   public void acceptHeightMapMessage(HeightMapMessage heightMapMessage)
   {
      // Even if the height map is publishing, we aren't going to update anything with that data unless it's active
      if (!isActive())
         return;

      HeightMapData heightMapData = HeightMapMessageTools.unpackMessageToHeightMapData(heightMapMessage);
      executorService.clearQueueAndExecute(() -> processHeightMapData(heightMapData));

      getFrequency(PerceptionAPI.HEIGHT_MAP_MESSAGE).ping();
   }

   private void updateHeightMapImage()
   {
      DoublePointer minVal = new DoublePointer(1);
      DoublePointer maxVal = new DoublePointer(1);
      Point minLoc = new Point();
      Point maxLoc = new Point();

      opencv_core.minMaxLoc(heightMap, minVal, maxVal, minLoc, maxLoc, null);

      // Normalize depth to 8-bit
      Mat normalized = new Mat();
      double alpha = 255.0 / (maxVal.get() - minVal.get());
      double beta = -minVal.get() * alpha;
      heightMap.convertTo(normalized, opencv_core.CV_8U, alpha, beta);

      // Apply colormap
      Mat colorized = new Mat();
      opencv_imgproc.applyColorMap(normalized, colorized, opencv_imgproc.COLORMAP_JET);

      heightMapImageVisualizer.setImage(colorized, PixelFormat.BGR8);
   }

   public void acceptTerrainMapMessage(TerrainMapMessage terrainMapMessage)
   {
      // Even if the height map is publishing, we aren't going to update anything with that data unless it's active
      if (!isActive())
         return;

      if (colorBasedOnTraversability.get())
      {
         TerrainMapData terrainMapData = TerrainMapMessageTools.unpackMessage(terrainMapMessage);
         executorService.clearQueueAndExecute(() -> processTerrainMapData(terrainMapData));
      }

      getFrequency(PerceptionAPI.HEIGHT_MAP_MESSAGE).ping();
   }

   private void processHeightMapData(HeightMapData heightMapData)
   {
      if (heightMap == null)
      {
         heightMap = new Mat(heightMapData.getCellsPerAxis(), heightMapData.getCellsPerAxis(), opencv_core.CV_32FC1);
      }

      latestHeightMapData = heightMapData;
      HeightMapTools.convertHeightMapDataToMat(heightMap, latestHeightMapData);

      // This prevents the rendering from happening too early, it was throwing exceptions
      if (stopwatch.lapElapsed() > 3)
         updateHeightMapImage();
   }

   private void processTerrainMapData(TerrainMapData terrainMapData)
   {
      latestTerrainMapData = terrainMapData;

      if (traversabilityScore == null)
      {
         traversabilityScore = new Mat(latestHeightMapData.getCellsPerAxis(), latestHeightMapData.getCellsPerAxis(), opencv_core.CV_32FC1);
      }

      float[] traversabilityScoreMap = latestTerrainMapData.getTraversabilityScoreMap();
      FloatBuffer traversabilityScoreBuffer = traversabilityScore.createBuffer();
      traversabilityScoreBuffer.put(traversabilityScoreMap);
   }

   @Override
   public void setActive(boolean active)
   {
      super.setActive(active);
      // Nothing is drawn unless the height map is requested, so turning the visualizer on requests it, and off stops it
      setRequestHeightMap(active);
      if (!active)
      {
         executorService.clearTaskQueue();
      }
   }

   @Override
   public void renderImGuiWidgets()
   {
      ImGui.indent();
      if (ros2Node != null && ImGui.button(labels.get("Reset Ground to Feet")))
         publisherMap.publish(PerceptionAPI.RESET_HEIGHT_MAP);

      if (ros2Node != null && ImGui.button(labels.get("Lower Height Map Backdrop")))
         publisherMap.publish(PerceptionAPI.LOWER_HEIGHT_MAP_BACKDROP);

      if (heightMapRequestHeartbeat != null && ImGui.checkbox(labels.get("Request Height Map"), requestHeightMap))
         heightMapRequestHeartbeat.setAlive(requestHeightMap.get());

      if (chunkMapRequestHeartbeat != null && ImGui.checkbox(labels.get("Request Chunk Map"), requestChunkMap))
         chunkMapRequestHeartbeat.setAlive(requestChunkMap.get());

      if (terrainMapRequestHeartbeat != null && ImGui.checkbox(labels.get("Request Terrain Map"), requestTerrainMap))
         terrainMapRequestHeartbeat.setAlive(requestTerrainMap.get());

      if (heightMapControllerRequestHeartbeat != null && ImGui.checkbox(labels.get("Send Height Map to Controller"), requestHeightMapController))
         heightMapControllerRequestHeartbeat.setAlive(requestHeightMapController.get());

      if (ImGui.collapsingHeader(labels.get("Visualization Options")))
      {
         ImGui.checkbox(labels.get("Enable Height Map"), enableHeightMapRenderer);
         ImGui.checkbox(labels.get("Enable Chunked Map"), enableChunkedMapRenderer);
         ImGui.checkbox(labels.get("Show Traversability"), colorBasedOnTraversability);
      }

      if (heightMapParameterTuner != null && ImGui.collapsingHeader(labels.get("Height Map Parameters")))
         heightMapParameterTuner.renderImGuiWidgetsWithUpdateButton();
      ImGui.unindent();
   }

   @Override
   public void update()
   {
      super.update();

      // From the visualizer side, if we don't want to visualize any height map, we don't need to update any graphics
      if (!isActive())
         return;

      if (latestHeightMapData != null && !heightMapRenderer.isHasBeenCreated())
      {
         int numberOfCells = latestHeightMapData.getCellsPerAxis() * latestHeightMapData.getCellsPerAxis();
         heightMapRenderer.create(numberOfCells);
         stopwatch.start();
      }

      if (cellsPerAxisOfChunks > 0)
      {
         chunkedMapRenderer.removeOldRenderers();
         chunkedMapRenderer.create();
      }

      if (enableHeightMapRenderer.get() && heightMapRenderer.isHasBeenCreated())
      {
         // An additional check here to make sure that we have data in the image
         if (heightMap != null && heightMap.ptr(0) != null)
         {
            double heightMapCenterX = latestHeightMapData.getGridCenter().getX();
            double heightMapCenterY = latestHeightMapData.getGridCenter().getY();
            double cellSize = latestHeightMapData.getCellSize();
            int centerIndex = HeightMapTools.computeCenterIndex(latestHeightMapData.getMapSize(), cellSize);
            heightMapRenderer.update(heightMap,
                                     traversabilityScore,
                                     colorBasedOnTraversability.get(),
                                     (float) heightMapCenterX,
                                     (float) heightMapCenterY,
                                     centerIndex,
                                     (float) cellSize);
         }
      }

      if (enableChunkedMapRenderer.get())
      {
         chunkedMapRenderer.update();
      }
   }

   @Override
   public void getRenderables(Array<Renderable> renderables, Pool<Renderable> pool, Set<RDXSceneLevel> sceneLevels)
   {
      // From the visualizer side, if we don't want to visualize any height map, we don't need to update any graphics
      if (!isActive())
         return;

      if (sceneLevelCheck(sceneLevels))
      {
         if (enableChunkedMapRenderer.get())
         {
            chunkedMapRenderer.getRenderables(renderables, pool);
         }

         if (enableHeightMapRenderer.get() && heightMapRenderer.isHasBeenCreated())
         {
            heightMapRenderer.getRenderables(renderables, pool);
         }
      }
   }

   @Override
   public void destroy()
   {
      if (chunkMapRequestHeartbeat != null)
         chunkMapRequestHeartbeat.destroy();
      if (heightMapRequestHeartbeat != null)
         heightMapRequestHeartbeat.destroy();
      if (terrainMapRequestHeartbeat != null)
         terrainMapRequestHeartbeat.destroy();
      if (heightMapControllerRequestHeartbeat != null)
         heightMapControllerRequestHeartbeat.destroy();

      super.destroy();
      executorService.destroy();
      chunkedMapRenderer.destroy();
      heightMapRenderer.dispose();
   }

   public void setupChunkMapRequestHeartbeat(ROS2Node ros2Node)
   {
      chunkMapRequestHeartbeat = new ROS2Heartbeat(ros2Node, PerceptionAPI.REQUEST_CHUNK_MAP);
      chunkMapRequestHeartbeat.setAlive(requestChunkMap.get());
   }

   public void setupHeightMapRequestHeartbeat(ROS2Node ros2Node)
   {
      heightMapRequestHeartbeat = new ROS2Heartbeat(ros2Node, PerceptionAPI.REQUEST_HEIGHT_MAP);
      heightMapRequestHeartbeat.setAlive(requestHeightMap.get());
   }

   public void setupTerrainMapRequestHeartbeat(ROS2Node ros2Node)
   {
      terrainMapRequestHeartbeat = new ROS2Heartbeat(ros2Node, PerceptionAPI.REQUEST_TERRAIN_MAP);
      terrainMapRequestHeartbeat.setAlive(requestTerrainMap.get());
   }

   /** Same as checking "Request Height Map". Takes effect immediately if the heartbeat is already set up. */
   public void setRequestHeightMap(boolean request)
   {
      requestHeightMap.set(request);
      if (heightMapRequestHeartbeat != null)
         heightMapRequestHeartbeat.setAlive(request);
   }

   /** Same as checking "Request Terrain Map". Takes effect immediately if the heartbeat is already set up. */
   public void setRequestTerrainMap(boolean request)
   {
      requestTerrainMap.set(request);
      if (terrainMapRequestHeartbeat != null)
         terrainMapRequestHeartbeat.setAlive(request);
   }

   /**
    * Adds a "Height Map Parameters" section to this visualizer that tunes the height map parameters of the remote
    * mapping process (ActiveMappingParameterToolBox). The tuner is disabled until the remote's values arrive.
    * <p>
    * The cell size and the local and global widths are read only: the mapping sizes its GPU buffers from them once at
    * startup but reads the cell size every frame, so changing them live makes the kernels index past the buffers and
    * crashes the process.
    */
   public void setupHeightMapParameterTuner(ROS2Node ros2Node)
   {
      heightMapParameterTuner = new ImGuiRemoteROS2StoredPropertySet(ros2Node, new HeightMapParameters(), PerceptionComms.HEIGHT_MAP_PARAMETERS);
      heightMapParameterTuner.setReadOnly(HeightMapParameters.cellSize);
      heightMapParameterTuner.setReadOnly(HeightMapParameters.localWidthInMeters);
      heightMapParameterTuner.setReadOnly(HeightMapParameters.globalWidthInMeters);
   }

   public void setupHeightMapControllerRequestHeartbeat(ROS2Node ros2Node)
   {
      heightMapControllerRequestHeartbeat = new ROS2Heartbeat(ros2Node, PerceptionAPI.REQUEST_HEIGHT_MAP_FOR_CONTROLLER);
      heightMapControllerRequestHeartbeat.setAlive(requestHeightMapController.get());
   }

   public HeightMapData getLatestHeightMapData()
   {
      return isActive() ? latestHeightMapData : null;
   }

   public TerrainMapData getLatestTerrainMapData()
   {
      return isActive() ? latestTerrainMapData : null;
   }

   public RDXImageVisualizer getHeightMapImageVisualizer()
   {
      return heightMapImageVisualizer;
   }
}