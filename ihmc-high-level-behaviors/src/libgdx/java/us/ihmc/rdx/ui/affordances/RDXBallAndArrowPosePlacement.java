package us.ihmc.rdx.ui.affordances;

import com.badlogic.gdx.graphics.Color;
import com.badlogic.gdx.graphics.g3d.ModelInstance;
import com.badlogic.gdx.graphics.g3d.Renderable;
import com.badlogic.gdx.graphics.g3d.RenderableProvider;
import com.badlogic.gdx.math.Matrix4;
import com.badlogic.gdx.utils.Array;
import com.badlogic.gdx.utils.Pool;
import imgui.flag.ImGuiMouseButton;
import imgui.flag.ImGuiStyleVar;
import imgui.internal.ImGui;
import imgui.internal.flag.ImGuiItemFlags;
import org.lwjgl.openvr.InputDigitalActionData;
import us.ihmc.commons.thread.Notification;
import us.ihmc.euclid.geometry.Pose3D;
import us.ihmc.euclid.geometry.interfaces.Pose3DReadOnly;
import us.ihmc.euclid.matrix.RotationMatrix;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.tuple3D.Point3D32;
import us.ihmc.euclid.tuple3D.Vector3D32;
import us.ihmc.euclid.tuple3D.interfaces.Point3DReadOnly;
import us.ihmc.rdx.imgui.ImGuiTools;
import us.ihmc.rdx.imgui.ImGuiUniqueLabelMap;
import us.ihmc.rdx.input.ImGui3DViewInput;
import us.ihmc.rdx.input.editor.RDXUIActionMap;
import us.ihmc.rdx.input.editor.RDXUITrigger;
import us.ihmc.rdx.tools.LibGDXTools;
import us.ihmc.rdx.tools.RDXModelBuilder;
import us.ihmc.rdx.vr.RDXVRManager;
import us.ihmc.robotics.robotSide.RobotSide;

import java.util.function.Consumer;
import java.util.function.DoubleBinaryOperator;
import java.util.function.DoubleSupplier;

public class RDXBallAndArrowPosePlacement implements RenderableProvider
{
   private final ImGuiUniqueLabelMap labels = new ImGuiUniqueLabelMap(getClass());
   private String startPlacementButtonText = "Place Goal";
   private String startPlacementButtonDisabledText = "Placing Goal";
   private String stopPlacementButtonText = "Clear Goal";
   private ModelInstance sphere;
   private ModelInstance arrow;
   private RDXUIActionMap placeGoalActionMap;
   private boolean placingGoal = false;
   private boolean placingPosition = true;
   private final Pose3D goalPoseForReading = new Pose3D();
   private final Point3D32 tempSpherePosition = new Point3D32();
   private final Vector3D32 tempRotationVector = new Vector3D32();
   private final RigidBodyTransform tempTransform = new RigidBodyTransform();
   private final RotationMatrix arrowRotationMatrix = new RotationMatrix();
   private Consumer<Pose3D> placedPoseConsumer;
   private final Notification placedNotification = new Notification();
   private Runnable onStartPositionPlacement;
   private Runnable onEndPositionPlacement;
   /**
    * Optional height of a horizontal plane to pick on instead of the rendered scene.
    * Keeps X and Y steady when the height provider moves the sphere.
    */
   private DoubleSupplier pickPlaneHeightSupplier;
   /** Optional height for the placed position from its X and Y. NaN keeps the picked height */
   private DoubleBinaryOperator positionHeightProvider;

   public void create(Color color)
   {
      create(null, color);
   }

   public void create(Color color, String startPlacementButtonText, String startPlacementButtonDisabledText, String stopPlacementButtonText)
   {
      create(null, color, startPlacementButtonText, startPlacementButtonDisabledText, stopPlacementButtonText);
   }

   public void create(Consumer<Pose3D> placedPoseConsumer, Color color)
   {
      create(placedPoseConsumer, color, startPlacementButtonText, startPlacementButtonDisabledText, stopPlacementButtonText);
   }

   public void create(Consumer<Pose3D> placedPoseConsumer,
                      Color color,
                      String startPlacementButtonText,
                      String startPlacementButtonDisabledText,
                      String stopPlacementButtonText)
   {
      this.placedPoseConsumer = placedPoseConsumer;
      float sphereRadius = 0.03f;
      sphere = RDXModelBuilder.createSphere(sphereRadius, color);
      arrow = RDXModelBuilder.createArrow(sphereRadius * 6.0, color);

      placeGoalActionMap = new RDXUIActionMap(startAction ->
      {
         placingGoal = true;
         placingPosition = true;

         if (onStartPositionPlacement != null)
            onStartPositionPlacement.run();
      });
      placeGoalActionMap.mapAction(RDXUITrigger.POSITION_LEFT_CLICK, trigger ->
      {
         placingPosition = false;
         if (onEndPositionPlacement != null)
            onEndPositionPlacement.run();
      });
      placeGoalActionMap.mapAction(RDXUITrigger.ORIENTATION_LEFT_CLICK, trigger ->
      {
         onPlaced();

         placingGoal = false;
      });
      placeGoalActionMap.mapAction(RDXUITrigger.RIGHT_CLICK, trigger ->
      {
         placingGoal = false;

         if (placingPosition && onEndPositionPlacement != null)
            onEndPositionPlacement.run();
      });

      this.startPlacementButtonText = startPlacementButtonText;
      this.startPlacementButtonDisabledText = startPlacementButtonDisabledText;
      this.stopPlacementButtonText = stopPlacementButtonText;

      clear();
   }

   public void processImGui3DViewInput(ImGui3DViewInput input)
   {
      if (placingGoal && input.isWindowHovered())
      {
         Point3DReadOnly pickPointInWorld;
         if (pickPlaneHeightSupplier == null)
            pickPointInWorld = input.getPickPointInWorld();
         else
            pickPointInWorld = input.getGroundPickPointInWorld(pickPlaneHeightSupplier.getAsDouble());

         if (placingPosition)
         {
            float z = pickPointInWorld.getZ32();
            if (positionHeightProvider != null)
            {
               double providedHeight = positionHeightProvider.applyAsDouble(pickPointInWorld.getX(), pickPointInWorld.getY());
               if (!Double.isNaN(providedHeight))
                  z = (float) providedHeight;
            }
            sphere.transform.setTranslation(pickPointInWorld.getX32(), pickPointInWorld.getY32(), z);
            LibGDXTools.toEuclid(sphere.transform, tempSpherePosition);

            goalPoseForReading.setToZero();
            goalPoseForReading.prependTranslation(tempSpherePosition);

            if (input.mouseReleasedWithoutDrag(ImGuiMouseButton.Left))
            {
               placeGoalActionMap.triggerAction(RDXUITrigger.POSITION_LEFT_CLICK);
            }
         }
         else // placing orientation
         {
            LibGDXTools.toEuclid(sphere.transform, tempSpherePosition);
            LibGDXTools.toLibGDX(tempSpherePosition, arrow.transform);

            tempRotationVector.set(pickPointInWorld);
            tempRotationVector.sub(tempSpherePosition);

            double yaw = Math.atan2(tempRotationVector.getY(), tempRotationVector.getX());
            arrowRotationMatrix.setToYawOrientation(yaw);
            LibGDXTools.toLibGDX(arrowRotationMatrix, arrow.transform);

            goalPoseForReading.set(tempSpherePosition, arrowRotationMatrix);

            if (input.mouseReleasedWithoutDrag(ImGuiMouseButton.Left))
            {
               placeGoalActionMap.triggerAction(RDXUITrigger.ORIENTATION_LEFT_CLICK);
            }
         }

         if (input.mouseReleasedWithoutDrag(ImGuiMouseButton.Right))
         {
            placeGoalActionMap.triggerAction(RDXUITrigger.RIGHT_CLICK);
         }
      }
   }

   public void handleVREvents(RDXVRManager vrManager)
   {
      vrManager.getContext().getController(RobotSide.LEFT).runIfConnected(controller ->
      {
         InputDigitalActionData triggerClick = controller.getClickTriggerActionData();
         if (triggerClick.bChanged() && triggerClick.bState())
         {
            placingGoal = true;
         }
         if (triggerClick.bChanged() && !triggerClick.bState())
         {
            placingGoal = false;
            onPlaced();
         }

         controller.getTransformZUpToWorld(sphere.transform);
         controller.getTransformZUpToWorld(arrow.transform);
      });
   }

   private void onPlaced()
   {
      if (placedPoseConsumer != null)
         placedPoseConsumer.accept(goalPoseForReading);

      placedNotification.set();
   }

   public boolean renderPlaceGoalButton()
   {
      return renderPlaceGoalButton(true);
   }

   /**
    * @param includeClearButton whether to draw the clear button after the place button, for panels that clear the goal
    *                           with their own button
    */
   public boolean renderPlaceGoalButton(boolean includeClearButton)
   {
      boolean placementStarted = false;

      boolean pushedFlags = false;
      if (placingGoal)
      {
         ImGui.pushItemFlag(ImGuiItemFlags.Disabled, true);
         ImGui.pushStyleVar(ImGuiStyleVar.Alpha, 0.6f);
         pushedFlags = true;
      }
      if (ImGui.button(labels.get(pushedFlags ? startPlacementButtonDisabledText : startPlacementButtonText)))
      {
         placementStarted = true;
         placeGoalActionMap.start();
      }
      if (pushedFlags)
      {
         ImGui.popItemFlag();
         ImGui.popStyleVar();
      }
      if (ImGui.isItemHovered())
      {
         ImGui.setTooltip("Hold Ctrl and scroll the mouse wheel while placing to adjust Z.");
      }
      if (includeClearButton)
      {
         ImGui.sameLine();
         ImGui.beginDisabled(!isPlaced());
         if (ImGui.button(labels.get(stopPlacementButtonText)))
         {
            clear();
         }
         ImGui.endDisabled();
      }

      if ((isPlacingGoal() || isPlacingPosition()) && ImGui.isKeyPressed(ImGuiTools.getEscapeKey()))
         clear();

      return placementStarted;
   }

   @Override
   public void getRenderables(Array<Renderable> renderables, Pool<Renderable> pool)
   {
      if (isPlaced())
      {
         sphere.getRenderables(renderables, pool);
         arrow.getRenderables(renderables, pool);
      }
   }

   public boolean isPlaced()
   {
      return !Float.isNaN(sphere.transform.val[Matrix4.M03]);
   }

   public boolean isPlacingGoal()
   {
      return placingGoal;
   }

   public boolean isPlacingPosition()
   {
      return placingPosition;
   }

   public RDXUIActionMap getPlaceGoalActionMap()
   {
      return placeGoalActionMap;
   }

   public void clear()
   {
      placingGoal = false;
      placingPosition = true;
      if (sphere != null)
         sphere.transform.val[Matrix4.M03] = Float.NaN;
      if (arrow != null)
         arrow.transform.val[Matrix4.M03] = Float.NaN;
   }

   public Pose3DReadOnly getGoalPose()
   {
      return goalPoseForReading;
   }

   public void setGoalPoseAndPassOn(Pose3DReadOnly pose)
   {
      setGoalPoseNoCallbacks(pose);
      onPlaced();
   }

   public void setGoalPoseNoCallbacks(Pose3DReadOnly pose)
   {
      if (pose == null)
      {
         clear();
      }
      else
      {
         LibGDXTools.toLibGDX(pose.getPosition(), sphere.transform);
         LibGDXTools.toLibGDX(pose, tempTransform, arrow.transform);
      }
      goalPoseForReading.set(pose);
   }

   public void setOnStartPositionPlacement(Runnable onStartPositionPlacement)
   {
      this.onStartPositionPlacement = onStartPositionPlacement;
   }

   public void setOnEndPositionPlacement(Runnable onEndPositionPlacement)
   {
      this.onEndPositionPlacement = onEndPositionPlacement;
   }

   public void setPickPlaneHeightSupplier(DoubleSupplier pickPlaneHeightSupplier)
   {
      this.pickPlaneHeightSupplier = pickPlaneHeightSupplier;
   }

   public void setPositionHeightProvider(DoubleBinaryOperator positionHeightProvider)
   {
      this.positionHeightProvider = positionHeightProvider;
   }

   public Notification getPlacedNotification()
   {
      return placedNotification;
   }

   public void setStartPlacementButtonText(String startPlacementButtonText)
   {
      this.startPlacementButtonText = startPlacementButtonText;
   }

   public void setStartPlacementButtonDisabledText(String startPlacementButtonDisabledText)
   {
      this.startPlacementButtonDisabledText = startPlacementButtonDisabledText;
   }
}
