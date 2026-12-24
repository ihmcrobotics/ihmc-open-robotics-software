package us.ihmc.rdx.ui.teleoperation;

import com.badlogic.gdx.graphics.g3d.Renderable;
import com.badlogic.gdx.utils.Array;
import com.badlogic.gdx.utils.Pool;
import controller_msgs.StopAllTrajectoryMessage;
import com.badlogic.gdx.graphics.Color;
import imgui.ImGui;
import imgui.flag.ImGuiCol;
import imgui.flag.ImGuiInputTextFlags;
import imgui.type.ImBoolean;
import imgui.type.ImDouble;
import imgui.type.ImString;
import us.ihmc.avatar.drcRobot.DRCRobotModel;
import us.ihmc.avatar.drcRobot.ROS2SyncedRobotModel;
import us.ihmc.avatar.ros2.ROS2ControllerHelper;
import us.ihmc.behaviors.tools.WholeBodyCommandLimits;
import us.ihmc.behaviors.tools.interfaces.LogToolsLogger;
import us.ihmc.euclid.geometry.interfaces.Pose3DReadOnly;
import us.ihmc.log.LogTools;
import us.ihmc.rdx.simulation.RDXTeleportRobotTool;
import us.ihmc.simulationconstructionset.util.ground.TerrainObject3D;
import us.ihmc.behaviors.tools.walkingController.ControllerStatusTracker;
import us.ihmc.behaviors.tools.yo.YoVariableClientHelper;
import us.ihmc.commons.FormattingTools;
import us.ihmc.commons.MathTools;
import us.ihmc.euclid.referenceFrame.FramePose3D;
import us.ihmc.euclid.referenceFrame.FrameQuaternion;
import us.ihmc.euclid.referenceFrame.ReferenceFrame;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.footstepPlanning.LocomotionParameters;
import us.ihmc.graphicsDescription.appearance.YoAppearance;
import us.ihmc.humanoidRobotics.communication.packets.HumanoidMessageTools;
import us.ihmc.rdx.imgui.ImGuiTools;
import us.ihmc.rdx.imgui.ImGuiUniqueLabelMap;
import us.ihmc.rdx.imgui.RDXPanel;
import us.ihmc.rdx.input.ImGui3DViewInput;
import us.ihmc.rdx.sceneManager.RDXSceneLevel;
import us.ihmc.rdx.ui.RDX3DPanel;
import us.ihmc.rdx.ui.RDXBaseUI;
import us.ihmc.rdx.ui.affordances.RDXArmManager;
import us.ihmc.rdx.ui.affordances.RDXInteractableFoot;
import us.ihmc.rdx.ui.affordances.RDXInteractableHand;
import us.ihmc.rdx.ui.affordances.RDXInteractableRobotLink;
import us.ihmc.rdx.ui.affordances.RDXInteractableTools;
import us.ihmc.rdx.ui.affordances.RDXRobotCollidable;
import us.ihmc.rdx.ui.collidables.RDXRobotCollisionModel;
import us.ihmc.rdx.ui.hands.RDXHandInterface.HandAction;
import us.ihmc.rdx.ui.hands.RDXHandManager;
import us.ihmc.rdx.ui.interactable.RDXHumanoidDoFsWidgets;
import us.ihmc.rdx.ui.interactable.RDXPelvisAndTorsoSliders;
import us.ihmc.robotics.referenceFrames.MutableReferenceFrame;
import us.ihmc.rdx.ui.teleoperation.locomotion.RDXLocomotionManager;
import us.ihmc.rdx.vr.RDXVRContext;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotics.partNames.ArmJointName;
import us.ihmc.robotics.partNames.NeckJointName;
import us.ihmc.robotics.partNames.SpineJointName;
import us.ihmc.robotics.physics.RobotCollisionModel;
import us.ihmc.robotics.robotSide.RobotSide;
import us.ihmc.robotics.robotSide.SideDependentList;
import us.ihmc.scs2.definition.robot.RobotDefinition;
import us.ihmc.tools.gui.YoAppearanceTools;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.function.Consumer;
import java.util.function.Supplier;

/**
 * The teleoperation manager is the top level class for managing UI for
 * teleoperation of a humanoid robot. It should contain a bunch of additional
 * "sub managers" and UI tools with clear sub-domains.
 * <br/>
 * This class manages the communications with the robot which include ROS 2
 * and YoVariable Client-Server protocols. It should strive to allow field
 * members access to these communications in order not to duplicate
 * network traffic or overhead. This is not always possible or easy due
 * to threading constraints.
 * <br/>
 * The interactable robot parts are all in this class so they can be shared
 * by the sub managers.
 * <br/>
 * Sub managers:
 * <ul>
 * <li>{@link RDXArmManager Arm manager}</li>
 * <li>{@link RDXHandManager Hand configuration manager} - lives inside the arm manager</li>
 * <li>{@link RDXLocomotionManager Locomotion manager}</li>
 * </ul>
 *
 * TODO:
 * <ul>
 * <li>Possibly extract simple controller controls to a smaller panel class, like remote safety controls or something.</li>
 * </ul>
 */
public class RDXTeleoperationManager extends RDXPanel
{
   RDXBaseUI baseUI;

   private final ImGuiUniqueLabelMap labels = new ImGuiUniqueLabelMap(getClass());
   private final ROS2ControllerHelper ros2Helper;
   private final YoVariableClientHelper yoVariableClientHelper;
   private final DRCRobotModel robotModel;
   private final SideDependentList<Boolean> hasArms = new SideDependentList<>();
   private boolean hasEitherArm = false;
   private boolean hasHead = false;
   private final ROS2SyncedRobotModel syncedRobot;
   private final ImBoolean showGraphics = new ImBoolean(true);
   private final RDXTeleoperationParameters teleoperationParameters;
   private final RDXHardwareControlStateManager hardwareControlStateManager;
   // Red: the color for stop and errors only
   private static final int STOP_ALL_COLOR = new Color(0.80f, 0.08f, 0.08f, 1.0f).toIntBits();
   private static final int STOP_ALL_HOVERED_COLOR = new Color(0.95f, 0.15f, 0.15f, 1.0f).toIntBits();
   private static final int STOP_ALL_ACTIVE_COLOR = new Color(0.60f, 0.05f, 0.05f, 1.0f).toIntBits();
   private final List<Consumer<String>> stopAllListeners = new ArrayList<>();
   private String stopAllDescription = "Stops walking, mimic and arm motions.";

   /** The pelvis height and torso orientation the robot's whole-body policy was trained for */
   private final WholeBodyCommandLimits wholeBodyCommandLimits;
   private final RDXPelvisAndTorsoSliders pelvisAndTorsoSliders;
   /** The chest interactable's pose with its orientation clamped to the torso limits */
   private final MutableReferenceFrame clampedChestFrame = new MutableReferenceFrame("clampedChestCommand", ReferenceFrame.getWorldFrame());
   private final RDXHumanoidDoFsWidgets dofsWidgets;
   private final RDXDesiredRobot desiredRobot;
   private RDXRobotCollisionModel avoidanceCollisionModel;
   private RDXRobotCollisionModel contactCollisionModel;
   private RDXArmManager armManager;
   private final RDXLocomotionManager locomotionManager;
   private final ImBoolean interactablesEnabled = new ImBoolean(false);
   private final SideDependentList<RDXInteractableFoot> interactableFeet = new SideDependentList<>();
   private final SideDependentList<RDXInteractableHand> interactableHands = new SideDependentList<>();
   private RDXInteractableRobotLink interactableChest;
   private RDXInteractableRobotLink interactablePelvis;
   private RDXInteractableRobotLink interactableHead;
   private final ArrayList<RDXInteractableRobotLink> allInteractableRobotLinks = new ArrayList<>();
   private final ImString tempImGuiText = new ImString(1000);
   private final boolean interactablesAvailable;
   private final RDXWholeBodyIKManager wholeBodyIKManager;
   /** Edits the stored "Trajectory time" value under a clearer name. The stored key keeps its name so saved files still load. */
   private final ImDouble trajectoryDuration = new ImDouble();
   /** When set, a Reset Sim button is shown at the top of the 3D view. Left unset for the real robot. */
   private Runnable resetSimulationCallback;
   private Supplier<? extends TerrainObject3D> teleportGroundTruthTerrain;
   private Consumer<Pose3DReadOnly> teleportSimulationCallback;

   /** This tracker should be shared with the sub-managers to keep the state consistent. */
   private final ControllerStatusTracker controllerStatusTracker;
   private final LogToolsLogger logToolsLogger = new LogToolsLogger();


   /**
    * For use without interactables available. May crash if a YoVariableClient is needed.
    */
   public RDXTeleoperationManager(ROS2SyncedRobotModel syncedRobot, ROS2ControllerHelper controllerHelper)
   {
      this(syncedRobot, controllerHelper, null, null, null);
   }

   /**
    * Enable interactables and use a YoVariable client to show wrist force arrows on
    * some robots.
    */
   public RDXTeleoperationManager(ROS2SyncedRobotModel syncedRobot,
                                  ROS2ControllerHelper controllerHelper,
                                  RobotCollisionModel robotSelfCollisionModel,
                                  RobotCollisionModel robotSelectionCollisionModel,
                                  YoVariableClientHelper yoVariableClientHelper)
   {
      this(syncedRobot, controllerHelper, robotSelfCollisionModel, robotSelectionCollisionModel, yoVariableClientHelper, new RDXHardwareControlStateManager(controllerHelper));
   }

   public RDXTeleoperationManager(ROS2SyncedRobotModel syncedRobot,
                                  ROS2ControllerHelper controllerHelper,
                                  RobotCollisionModel robotSelfCollisionModel,
                                  RobotCollisionModel robotSelectionCollisionModel,
                                  YoVariableClientHelper yoVariableClientHelper,
                                  RDXHardwareControlStateManager hardwareControlStateManager)
   {
      super("Teleoperation");

      this.hardwareControlStateManager = hardwareControlStateManager;

      setRenderMethod(this::renderImGuiWidgets);

      this.syncedRobot = syncedRobot;

      robotModel = controllerHelper.getRobotModel();
      hasHead = robotModel.getRobotVersion().hasHead();
      for (RobotSide side : RobotSide.values)
      {
         boolean hasArm = robotModel.getRobotVersion().hasArm(side);
         hasEitherArm |= hasArm;
         hasArms.put(side, hasArm);
      }
      ros2Helper = controllerHelper;
      this.yoVariableClientHelper = yoVariableClientHelper;

      teleoperationParameters = new RDXTeleoperationParameters(robotModel.getSimpleRobotName());
      teleoperationParameters.load();
      wholeBodyCommandLimits = WholeBodyCommandLimits.forRobot(robotModel.getSimpleRobotName());

      desiredRobot = new RDXDesiredRobot(robotModel);
      desiredRobot.setSceneLevels(RDXSceneLevel.VIRTUAL);

      controllerStatusTracker = new ControllerStatusTracker(logToolsLogger, ros2Helper.getROS2Node(), syncedRobot);

      locomotionManager = new RDXLocomotionManager(robotModel, controllerHelper, syncedRobot, controllerStatusTracker);
      locomotionManager.setHighLevelStateSupplier(hardwareControlStateManager::getCurrentHighLevelState);

      interactablesAvailable = robotSelfCollisionModel != null;
      if (interactablesAvailable)
      {
         avoidanceCollisionModel = new RDXRobotCollisionModel(robotSelfCollisionModel);
         contactCollisionModel = new RDXRobotCollisionModel(robotSelectionCollisionModel);
      }

      wholeBodyIKManager = new RDXWholeBodyIKManager(robotModel, teleoperationParameters, desiredRobot, ros2Helper, syncedRobot, controllerStatusTracker);

      // create the manager for the desired arm setpoints
      armManager = new RDXArmManager(controllerHelper,
                                     robotModel,
                                     syncedRobot,
                                     desiredRobot,
                                     teleoperationParameters,
                                     interactableHands,
                                     wholeBodyIKManager::getEnabled);

      pelvisAndTorsoSliders = new RDXPelvisAndTorsoSliders(syncedRobot, ros2Helper, teleoperationParameters, wholeBodyCommandLimits);
      // The sliders also hear home commands on the controller topic; this covers the Home button even if a node does not hear its own messages
      hardwareControlStateManager.setHomePoseSentListener(() ->
      {
         pelvisAndTorsoSliders.homePelvisHeight();
         pelvisAndTorsoSliders.homeTorso();
      });
      dofsWidgets = new RDXHumanoidDoFsWidgets(syncedRobot, ros2Helper, teleoperationParameters);

      RDXBaseUI.getInstance().getKeyBindings().register("Delete all Interactables", "Escape");
   }

   public void create(RDXBaseUI baseUI)
   {
      this.baseUI = baseUI;
      desiredRobot.create();
      dofsWidgets.getDesiredRobot().create();
      pelvisAndTorsoSliders.create();

      locomotionManager.create(baseUI);



      if (interactablesAvailable)
      {
         avoidanceCollisionModel.create(syncedRobot, YoAppearanceTools.makeTransparent(YoAppearance.DarkGreen(), 0.4));
         contactCollisionModel.create(syncedRobot, YoAppearanceTools.makeTransparent(YoAppearance.DarkRed(), 0.4));

         for (RDXRobotCollidable robotCollidable : contactCollisionModel.getRobotCollidables())
         {
            RobotDefinition robotDefinition = robotModel.getRobotDefinition();
            FullHumanoidRobotModel fullRobotModel = syncedRobot.getFullRobotModel();
            String modelFileName = RDXInteractableTools.getModelFileName(robotDefinition.getRigidBodyDefinition(robotCollidable.getRigidBodyName()));

            if (robotCollidable.getRigidBodyName().equals(fullRobotModel.getChest().getName()))
            {
               if (interactableChest == null)
               {
                  interactableChest = new RDXInteractableRobotLink();
                  interactableChest.create(robotCollidable,
                                           syncedRobot.getReferenceFrames().getChestFrame(),
                                           robotModel.getChestGraphicToFrameTransform(),
                                           new RigidBodyTransform(),
                                           modelFileName,
                                           baseUI.getPrimary3DPanel());
                  interactableChest.setActionExecutor(() ->
                                                      {
                                                         if (!wholeBodyIKManager.getEnabled())
                                                         {
                                                            RDXBaseUI.pushNotification("Commanding chest trajectory...");
                                                            processChestCommand();
                                                         }
                                                      });
                  // The gizmo cannot leave the torso orientations the policy was trained for
                  interactableChest.setPoseConstraint(this::constrainChestPose);
                  allInteractableRobotLinks.add(interactableChest);
               }
               else
               {
                  interactableChest.addAdditionalRobotCollidable(robotCollidable);
               }
            }
            if (robotCollidable.getRigidBodyName().equals(fullRobotModel.getPelvis().getName()))
            {
               if (interactablePelvis == null)
               {
                  interactablePelvis = new RDXInteractableRobotLink();
                  interactablePelvis.create(robotCollidable, syncedRobot.getReferenceFrames().getPelvisFrame(), modelFileName, baseUI.getPrimary3DPanel());
                  interactablePelvis.setActionExecutor(() ->
                                                       {
                                                          if (!wholeBodyIKManager.getEnabled())
                                                          {
                                                             processPelvis6DCommand();
                                                          }
                                                       });
                  // The gizmo cannot leave the pelvis heights the policy was trained for
                  interactablePelvis.setPoseConstraint(this::constrainPelvisPose);
                  allInteractableRobotLinks.add(interactablePelvis);
               }
               else
               {
                  interactablePelvis.addAdditionalRobotCollidable(robotCollidable);
               }
            }
            if (hasHead)
            {
               if (robotCollidable.getRigidBodyName().equals(fullRobotModel.getHead().getName()))
               {
                  if (interactableHead == null)
                  {
                     interactableHead = new RDXInteractableRobotLink();
                     interactableHead.create(robotCollidable,
                                             syncedRobot.getReferenceFrames().getHeadFrame(),
                                             RDXInteractableTools.getModelGraphicToBodyTransform(robotDefinition.getRigidBodyDefinition(robotCollidable.getRigidBodyName())),
                                             new RigidBodyTransform(),
                                             modelFileName,
                                             baseUI.getPrimary3DPanel());
                     interactableHead.setActionExecutor(() ->
                                                        {
                                                           if (!wholeBodyIKManager.getEnabled())
                                                           {
                                                              processHeadCommand();
                                                           }
                                                        });
                     allInteractableRobotLinks.add(interactableHead);
                  }
                  else
                  {
                     interactableHead.addAdditionalRobotCollidable(robotCollidable);
                  }
               }
            }
            for (RobotSide side : RobotSide.values)
            {
               if (RDXInteractableFoot.robotCollidableIsFoot(side, robotCollidable, fullRobotModel))
               {
                  if (!interactableFeet.containsKey(side))
                  {
                     RDXInteractableFoot interactableFoot = new RDXInteractableFoot(side, baseUI, robotCollidable, robotModel, fullRobotModel);
                     interactableFoot.setActionExecutor(() ->
                                                        {
                                                           if (!wholeBodyIKManager.getEnabled())
                                                           {
                                                              RDXBaseUI.pushNotification("Commanding foot trajectory...");
                                                              FramePose3D afterAnklePose = new FramePose3D();
                                                              afterAnklePose.setToZero(interactableFoot.getLinkFrame());
                                                              afterAnklePose.changeFrame(ReferenceFrame.getWorldFrame());
                                                              ros2Helper.publishToController(HumanoidMessageTools.createFootTrajectoryMessage(side,
                                                                                                                                              teleoperationParameters.getTrajectoryTime(),
                                                                                                                                              afterAnklePose));
                                                           }
                                                        });
                     interactableFeet.put(side, interactableFoot);
                     allInteractableRobotLinks.add(interactableFoot);
                  }
                  else
                  {
                     interactableFeet.get(side).addAdditionalRobotCollidable(robotCollidable);
                  }
               }
               if (hasArms.get(side) && RDXInteractableHand.robotCollidableIsHand(side, robotCollidable, fullRobotModel))
               {
                  if (!interactableHands.containsKey(side))
                  {
                     RDXInteractableHand interactableHand = new RDXInteractableHand(side,
                                                                                    baseUI,
                                                                                    robotCollidable,
                                                                                    robotModel,
                                                                                    syncedRobot,
                                                                                    yoVariableClientHelper);
                     interactableHands.put(side, interactableHand);
                     allInteractableRobotLinks.add(interactableHand);
                  }
                  else
                  {
                     interactableHands.get(side).addAdditionalRobotCollidable(robotCollidable);
                  }
               }
            }
         }

         if (hasEitherArm)
         {
            armManager.create(baseUI);
            for (RobotSide side : interactableHands.sides())
            {
               interactableHands.get(side).setActionExecutor(() ->
                                                             {
                                                                if (!wholeBodyIKManager.getEnabled())
                                                                {
                                                                   armManager.executeDesiredArmCommand(side);
                                                                }
                                                             });
               interactableHands.get(side).setOpenHand(() -> armManager.getHandManager().getHand(side).sendCommand(HandAction.OPEN));
               interactableHands.get(side).setCloseHand(() -> armManager.getHandManager().getHand(side).sendCommand(HandAction.CLOSE));
               interactableHands.get(side).setGotoArmHome(() -> armManager.executeArmHome(side));
            }
         }

         wholeBodyIKManager.setInteractables(interactableHands, interactableFeet, interactableChest, interactablePelvis);

         baseUI.getVRManager().getContext().addVRPickCalculator(this::calculateVRPick);
         baseUI.getVRManager().getContext().addVRInputProcessor(this::processVRInput);
         baseUI.getPrimary3DPanel().addImGui3DViewPickCalculator(this::calculate3DViewPick);
         baseUI.getPrimary3DPanel().addImGui3DViewInputProcessor(this::process3DViewInput);
         baseUI.getPrimary3DPanel().addImGuiOverlayAddition(this::renderTooltipsAndContextMenus);
         interactablesEnabled.set(true);
      }

      clearInteractablesAndLocomotionGraphics();
      baseUI.getPrimaryScene().addRenderableProvider(this::getRenderables);
      baseUI.getPrimary3DPanel().addImGuiOverlayAddition(this::renderResetSimulationOverlay);
      if (teleportSimulationCallback != null)
      {
         new RDXTeleportRobotTool().create(baseUI, teleportGroundTruthTerrain, this::getPelvisYawInWorld, this::teleportSimulation);
      }
   }

   /** Where the teleport arrow starts, so it points the way the robot faces now. */
   private double getPelvisYawInWorld()
   {
      FramePose3D pelvisPose = new FramePose3D(syncedRobot.getReferenceFrames().getPelvisFrame());
      pelvisPose.changeFrame(ReferenceFrame.getWorldFrame());
      return pelvisPose.getYaw();
   }

   private void teleportSimulation(Pose3DReadOnly midFeetGoal)
   {
      try
      {
         LogTools.info("Resetting the simulation with the robot at {}", midFeetGoal);
         teleportSimulationCallback.accept(midFeetGoal);
      }
      catch (RuntimeException exception)
      {
         LogTools.error("Failed to teleport the robot: {}", exception.getMessage());
         RDXBaseUI.pushNotification("Failed to teleport the robot");
      }
   }

   public void update()
   {
      hardwareControlStateManager.update();
      desiredRobot.update();
      dofsWidgets.getDesiredRobot().update();
      pelvisAndTorsoSliders.update();

      locomotionManager.update();
      armManager.update(interactablesEnabled.get());

      if (interactablesEnabled.get())
      {
         locomotionManager.updateWalkPathControlRing();

         if (interactablesAvailable)
         {
            for (RobotSide side : interactableHands.sides())
               desiredRobot.setArmShowing(side, wholeBodyIKManager.getEnabled());
            for (RobotSide side : interactableFeet.sides())
               desiredRobot.setLegShowing(side, wholeBodyIKManager.getEnabled());
            desiredRobot.setChestShowing(wholeBodyIKManager.getEnabled());
            desiredRobot.setPelvisShowing(wholeBodyIKManager.getEnabled());

            if (wholeBodyIKManager.getEnabled())
            {
               wholeBodyIKManager.update();

               // So the arm IK solvers will solve when whole body is deselected
               for (RobotSide side : RobotSide.values)
                  armManager.getArmIKSolvers().get(side).reset();
            }
            else if (hasEitherArm)
            {
               // So the whole body IK will solve when selected
               wholeBodyIKManager.reset();

               boolean handInteractablesAreDeleted = true;
               for (RobotSide side : interactableHands.sides())
               {
                  handInteractablesAreDeleted &= interactableHands.get(side).isDeleted();
               }
               desiredRobot.setActive(!handInteractablesAreDeleted);

               if (!handInteractablesAreDeleted)
               {
                  for (RobotSide side : interactableHands.sides())
                  {
                     desiredRobot.setArmShowing(side, !interactableHands.get(side).isDeleted());
                     desiredRobot.setArmColor(side, RDXIKSolverColors.getColor(armManager.getArmIKSolvers().get(side).getQuality()));
                  }
               }
            }

            for (RobotSide side : interactableFeet.sides())
            {
               if (interactableFeet.get(side).getBecomesModified().poll())
               {
                  locomotionManager.setLegControlModeToSingleSupportFootPosing();
               }
            }

            avoidanceCollisionModel.update();
            contactCollisionModel.update();

            for (RDXInteractableRobotLink robotPartInteractable : allInteractableRobotLinks)
               robotPartInteractable.update();
         }
      }

      boolean allAreDeleted = true;
      if (interactablesAvailable)
      {
         allAreDeleted &= interactableChest.isDeleted() && interactablePelvis.isDeleted();
         if (hasHead)
            allAreDeleted &= interactableHead.isDeleted();
         for (RobotSide side : interactableHands.sides())
            allAreDeleted &= interactableHands.get(side).isDeleted();
         for (RobotSide side : interactableFeet.sides())
            allAreDeleted &= interactableFeet.get(side).isDeleted();
      }
      desiredRobot.setActive(!allAreDeleted);
   }

   private void calculateVRPick(RDXVRContext vrContext)
   {
      if (interactablesEnabled.get())
      {
         locomotionManager.calculateWalkPathControlRingVRPick(vrContext);

         for (RDXInteractableRobotLink robotPartInteractable : allInteractableRobotLinks)
            robotPartInteractable.calculateVRPick(vrContext);
      }
   }

   private void processVRInput(RDXVRContext vrContext)
   {
      if (interactablesAvailable)
      {
         locomotionManager.processWalkPathControlRingVRInput(vrContext);

         for (RDXInteractableRobotLink robotPartInteractable : allInteractableRobotLinks)
            robotPartInteractable.processVRInput(vrContext);
      }
   }

   private void processPelvis6DCommand()
   {
      RDXBaseUI.pushNotification("Commanding pelvis  trajectory...");
      // The gizmo is kept within the limits, but the robot may have moved since
      FramePose3D desiredPelvisPose = new FramePose3D(interactablePelvis.getPose());
      desiredPelvisPose.changeFrame(ReferenceFrame.getWorldFrame());
      wholeBodyCommandLimits.clampPelvisHeight(desiredPelvisPose, syncedRobot.getReferenceFrames().getMidFeetUnderPelvisFrame());
      ros2Helper.publishToController(HumanoidMessageTools.createPelvisTrajectoryMessage(teleoperationParameters.getTrajectoryTime(), desiredPelvisPose));
   }

   /** Keeps the pelvis gizmo, given as its transform to world, within the height limits in the walking frame */
   private void constrainPelvisPose(RigidBodyTransform pelvisToWorld)
   {
      FramePose3D pelvisPose = new FramePose3D(ReferenceFrame.getWorldFrame(), pelvisToWorld);
      if (wholeBodyCommandLimits.clampPelvisHeight(pelvisPose, syncedRobot.getReferenceFrames().getMidFeetUnderPelvisFrame()))
         pelvisPose.get(pelvisToWorld);
   }

   /** Keeps the chest gizmo, given as its transform to world, within the torso orientation limits in the walking frame */
   private void constrainChestPose(RigidBodyTransform chestToWorld)
   {
      FrameQuaternion chestOrientation = new FrameQuaternion(ReferenceFrame.getWorldFrame(), chestToWorld.getRotation());
      if (wholeBodyCommandLimits.clampTorsoOrientation(chestOrientation, syncedRobot.getReferenceFrames().getMidFeetUnderPelvisFrame()))
         chestToWorld.getRotation().set(chestOrientation);
   }

   private void processChestCommand()
   {
      RDXBaseUI.pushNotification("Commanding chest trajectory...");
      SpineJointName[] spineJointNamesArray = syncedRobot.getRobotModel().getJointMap().getSpineJointNames();
      double[] desiredSpineJointValues = new double[spineJointNamesArray.length];

      // The gizmo is kept within the limits, but the robot may have moved since
      FramePose3D desiredChestPose = new FramePose3D(interactableChest.getPose());
      desiredChestPose.changeFrame(ReferenceFrame.getWorldFrame());
      FrameQuaternion desiredChestOrientation = new FrameQuaternion(desiredChestPose.getOrientation());
      wholeBodyCommandLimits.clampTorsoOrientation(desiredChestOrientation, syncedRobot.getReferenceFrames().getMidFeetUnderPelvisFrame());
      desiredChestPose.getOrientation().set(desiredChestOrientation);
      clampedChestFrame.update(transformToWorld -> desiredChestPose.get(transformToWorld));

      FramePose3D chestInPelvisFrame = new FramePose3D(clampedChestFrame.getReferenceFrame());
      chestInPelvisFrame.changeFrame(syncedRobot.getReferenceFrames().getPelvisFrame());

      double desiredYaw = chestInPelvisFrame.getYaw();
      double desiredPitch = chestInPelvisFrame.getPitch();
      double desiredRoll = chestInPelvisFrame.getRoll();

      for (int i = 0; i < spineJointNamesArray.length; i++)
      {
         switch (spineJointNamesArray[i])
         {
            case SPINE_YAW:
               desiredSpineJointValues[i] = desiredYaw;
               break;
            case SPINE_PITCH:
               desiredSpineJointValues[i] = desiredPitch;
               break;
            case SPINE_ROLL:
               desiredSpineJointValues[i] = desiredRoll;
               break;
            default:
               desiredSpineJointValues[i] = 0.0; // fallback
         }
      }
      ros2Helper.publishToController(HumanoidMessageTools.createChestHybridTrajectoryMessage(clampedChestFrame.getReferenceFrame(),
                                                                                             syncedRobot.getReferenceFrames().getPelvisFrame(),
                                                                                             desiredSpineJointValues,
                                                                                             teleoperationParameters.getTrajectoryTime()));
   }

   private void processHeadCommand()
   {
      RDXBaseUI.pushNotification("Commanding head trajectory...");
      NeckJointName[] neckJointNamesArray = syncedRobot.getRobotModel().getJointMap().getNeckJointNames();
      double[] desiredNeckJointValues = new double[neckJointNamesArray.length];

      FramePose3D headInChestFrame = new FramePose3D(interactableHead.getPose());
      headInChestFrame.changeFrame(syncedRobot.getReferenceFrames().getChestFrame());

      double desiredYaw = headInChestFrame.getYaw();
      double desiredPitch = headInChestFrame.getPitch();
      double desiredRoll = headInChestFrame.getRoll();

      for (int i = 0; i < neckJointNamesArray.length; i++)
      {
         switch (neckJointNamesArray[i])
         {
            case DISTAL_NECK_YAW:
               desiredNeckJointValues[i] = desiredYaw;
               break;
            case DISTAL_NECK_PITCH:
               desiredNeckJointValues[i] = desiredPitch;
               break;
            case DISTAL_NECK_ROLL:
               desiredNeckJointValues[i] = desiredRoll;
               break;
            default:
               desiredNeckJointValues[i] = 0.0; // fallback
         }
      }

      ros2Helper.publishToController(HumanoidMessageTools.createHeadHybridTrajectoryMessage(interactableHead.getPoseGizmo().getGizmoFrame(),
                                                                                            syncedRobot.getReferenceFrames().getChestFrame(),
                                                                                            desiredNeckJointValues,
                                                                                            teleoperationParameters.getTrajectoryTime()));
   }

   private void calculate3DViewPick(ImGui3DViewInput input)
   {
      if (interactablesEnabled.get())
      {
         locomotionManager.calculateWalkPathControlRing3DViewPick(input);

         if (interactablesAvailable)
         {
            for (RDXInteractableRobotLink robotPartInteractable : allInteractableRobotLinks)
               robotPartInteractable.calculate3DViewPick(input);
         }
      }
   }

   // This happens after update.
   private void process3DViewInput(ImGui3DViewInput input)
   {
      if (ImGui.isKeyPressed(ImGuiTools.getEscapeKey()))
         clearInteractablesAndLocomotionGraphics();

      if (interactablesEnabled.get())
      {
         locomotionManager.processWalkPathControlRing3dViewInput(input);

         if (interactablesAvailable)
         {
            interactableChest.process3DViewInput(input);
            interactablePelvis.process3DViewInput(input);
            if (hasHead)
               interactableHead.process3DViewInput(input);

            for (RobotSide side : interactableFeet.sides())
            {
               if (interactableFeet.get(side).process3DViewInput(input))
               {
                  locomotionManager.setLegControlModeToSingleSupportFootPosing();
               }
            }

            for (RobotSide side : interactableHands.sides())
            {
               interactableHands.get(side).process3DViewInput(input);
            }
         }
      }
   }

   public void renderImGuiWidgets()
   {
      renderStopAllButton();
      hardwareControlStateManager.renderImGuiWidgets();
      renderWholeBodyWidgets();
      locomotionManager.renderImGuiWidgets();
      hardwareControlStateManager.renderSectionsAfterLocomotion();
      armManager.renderImGuiWidgets();
   }

   private void renderStopAllButton()
   {
      ImGui.pushStyleColor(ImGuiCol.Button, STOP_ALL_COLOR);
      ImGui.pushStyleColor(ImGuiCol.ButtonHovered, STOP_ALL_HOVERED_COLOR);
      ImGui.pushStyleColor(ImGuiCol.ButtonActive, STOP_ALL_ACTIVE_COLOR);
      ImGui.pushStyleColor(ImGuiCol.Text, ImGuiTools.WHITE);
      float height = 2.0f * ImGui.getFrameHeight();
      boolean stopAll = ImGui.button(labels.get("STOP ALL"), ImGuiTools.calcTextSizeX("STOP ALL") + 6.0f * ImGui.getStyle().getFramePaddingX(), height);
      ImGui.popStyleColor(4);
      if (stopAll)
         stopAll("STOP ALL");

      ImGui.sameLine();
      float textStartY = ImGui.getCursorPosY();
      ImGui.textDisabled(stopAllDescription);
      ImGui.setCursorPosY(Math.max(ImGui.getCursorPosY(), textStartY + height + ImGui.getStyle().getItemSpacingY()));
   }

   /**
    * Stops everything the robot was asked to do from here: velocity walking, footsteps and waypoints, arm, chest, pelvis and
    * head trajectories, a mimic, and what the listeners add (behaviors, following and chat commands in apps that have them).
    *
    * @param reason shown in the notification and passed to the listeners
    */
   public void stopAll(String reason)
   {
      RDXBaseUI.pushNotification("Stopping all: " + reason);
      locomotionManager.stopWalking();
      ros2Helper.publishToController(new StopAllTrajectoryMessage());
      hardwareControlStateManager.stopAll();
      for (Consumer<String> stopAllListener : stopAllListeners)
         stopAllListener.accept(reason);
   }

   /**
    * Adds what STOP ALL also stops in this app, such as behaviors, following or chat commands. The listener gets the reason.
    *
    * @param description replaces the text next to the button, which lists what STOP ALL stops
    */
   public void addStopAllListener(Consumer<String> stopAllListener, String description)
   {
      stopAllListeners.add(stopAllListener);
      stopAllDescription = description;
   }

   private void renderResetSimulationOverlay()
   {
      if (resetSimulationCallback == null)
         return;

      RDX3DPanel primary3DPanel = baseUI.getPrimary3DPanel();
      String buttonLabel = labels.get("Reset Sim");
      float buttonWidth = ImGuiTools.calcTextSizeX("Reset Sim") + 2.0f * ImGui.getStyle().getFramePaddingX();
      float screenX = (primary3DPanel.getWindowDrawMinX() + primary3DPanel.getWindowDrawMaxX() - buttonWidth) / 2.0f;
      float screenY = primary3DPanel.getWindowDrawMinY() + ImGui.getStyle().getItemSpacingY();
      ImGui.setCursorScreenPos(screenX, screenY);
      if (ImGui.button(buttonLabel))
      {
         RDXBaseUI.pushNotification("Resetting RL simulation...");
         resetSimulationCallback.run();
      }
   }

   private void renderWholeBodyWidgets()
   {
      if (ImGuiTools.collapsingHeaderWithSummary(labels.get("Whole-Body Control"), "trajectory time, pelvis, torso, joints"))
      {
         float widgetStartX = 168.0f;
         ImGui.text("Trajectory Duration:");
         ImGuiTools.previousWidgetTooltip("""
                                          Duration in seconds of the trajectories sent from this panel.
                                          Arm and leg joint position control instead uses it per radian of the largest joint change
                                          (half of it for the arms), clamped to 0.5 to 20 seconds.""");
         ImGui.sameLine();
         ImGui.setCursorPosX(widgetStartX);
         trajectoryDuration.set(teleoperationParameters.getTrajectoryTime());
         ImGui.setNextItemWidth(-1);
         if (ImGuiTools.volatileInputDouble(labels.getHidden("Trajectory Duration"), trajectoryDuration, 0.1, 0.5, "%.2f s"))
         {
            double lowerBound = RDXTeleoperationParameters.trajectoryTime.hasLowerBound() ? RDXTeleoperationParameters.trajectoryTime.getLowerBound() : 0.0;
            double upperBound = RDXTeleoperationParameters.trajectoryTime.hasUpperBound() ? RDXTeleoperationParameters.trajectoryTime.getUpperBound() : Double.POSITIVE_INFINITY;
            teleoperationParameters.set(RDXTeleoperationParameters.trajectoryTime, MathTools.clamp(trajectoryDuration.get(), lowerBound, upperBound));
         }


         ImGui.spacing();
         ImGui.separator();
         ImGui.spacing();
         hardwareControlStateManager.renderWholeBodyCommandWidgets(widgetStartX);

         ImGui.spacing();
         ImGui.separator();
         ImGui.spacing();
         ImGui.text("Joint Position Control:");
         ImGui.sameLine();
         ImGui.setCursorPosX(widgetStartX);
         dofsWidgets.renderImGuiWidgets();

         ImGui.spacing();
         ImGui.separator();
         ImGui.spacing();
         pelvisAndTorsoSliders.renderImGuiWidgets(widgetStartX);
      }
   }

   private void renderTooltipsAndContextMenus()
   {
      for (RobotSide side : interactableHands.sides())
      {
         RDXInteractableHand interactableHand = interactableHands.get(side);
         if (interactableHand.getContextMenuNotification().poll())
         {
            ImGui.openPopup(labels.get(interactableHand.getContextMenuName()));
         }

         if (ImGui.beginPopup(labels.get(interactableHand.getContextMenuName())))
         {
            ImGui.text("Real robot joint angles:");

            tempImGuiText.clear();

            tempImGuiText.set(buildJointAnglesString(side, syncedRobot.getFullRobotModel()));
            ImGui.inputTextMultiline(labels.getHidden(side.getPascalCaseName() + "RealRobotJointAngles"), tempImGuiText, 0, 60, ImGuiInputTextFlags.ReadOnly);

            ImGui.text("Desired joint angles:");
            tempImGuiText.set(buildJointAnglesString(side, desiredRobot.getDesiredFullRobotModel()));
            ImGui.inputTextMultiline(labels.getHidden(side.getPascalCaseName() + "DesiredRobotJointAngles"),
                                     tempImGuiText,
                                     0,
                                     60,
                                     ImGuiInputTextFlags.ReadOnly);

            if (ImGui.menuItem("Close"))
               ImGui.closeCurrentPopup();
            ImGui.endPopup();
         }
      }
   }

   private String buildJointAnglesString(RobotSide side, FullHumanoidRobotModel fullRobotModel)
   {
      StringBuilder jointAnglesString = new StringBuilder();

      ArmJointName[] armJointNames = robotModel.getJointMap().getArmJointNames();
      int i = 0;
      for (ArmJointName armJoint : armJointNames)
      {
         if (fullRobotModel.getArmJoint(side, armJoint) != null)
         {
            double q = fullRobotModel.getArmJoint(side, armJoint).getQ();
            jointAnglesString.append(FormattingTools.getFormattedDecimal3D(q));
         }
         else
         {
            jointAnglesString.append("0.0");
         }
         if (i < armJointNames.length - 1)
         {
            jointAnglesString.append(",");
         }
         if ((i - 2) % 3 == 0)
         {
            jointAnglesString.append("\n");
         }
         else
         {
            jointAnglesString.append(" ");
         }

         ++i;
      }
      return jointAnglesString.toString();
   }

   // The create method adds the renderables, so this shouldn't be accessed externally.
   private void getRenderables(Array<Renderable> renderables, Pool<Renderable> pool, Set<RDXSceneLevel> sceneLevels)
   {
      if (sceneLevels.contains(RDXSceneLevel.VIRTUAL))
      {
         desiredRobot.getRenderables(renderables, pool, sceneLevels);
         dofsWidgets.getDesiredRobot().getRenderables(renderables, pool, sceneLevels);
         pelvisAndTorsoSliders.getRenderables(renderables, pool, sceneLevels);

         if (showGraphics.get())
         {
            locomotionManager.getRenderables(renderables, pool);
         }

         if (interactablesEnabled.get())
         {
            if (interactablesAvailable)
            {
               for (RDXInteractableRobotLink robotPartInteractable : allInteractableRobotLinks)
                  robotPartInteractable.getVirtualRenderables(renderables, pool);
            }

            locomotionManager.getWalkPathControlRingVirtualRenderables(renderables, pool);
         }
      }
   }

   public void clearInteractablesAndLocomotionGraphics()
   {
      locomotionManager.deleteAll();
      dofsWidgets.reset();
      pelvisAndTorsoSliders.disablePreview();

      for (RDXInteractableRobotLink robotPartInteractable : allInteractableRobotLinks)
         robotPartInteractable.delete();
   }

   public void destroy()
   {
      hardwareControlStateManager.destroy();
      desiredRobot.destroy();
      locomotionManager.destroy();
      armManager.destroy();
      dofsWidgets.destroy();
      pelvisAndTorsoSliders.destroy();
   }

   public ImBoolean getInteractablesEnabled()
   {
      return interactablesEnabled;
   }

   public RDXRobotCollisionModel getAvoidanceCollisionModel()
   {
      return avoidanceCollisionModel;
   }

   public LocomotionParameters getLocomotionParameters()
   {
      return locomotionManager.getLocomotionParameters();
   }

   public RDXLocomotionManager getLocomotionManager()
   {
      return locomotionManager;
   }

   public RDXArmManager getArmManager()
   {
      return armManager;
   }

   /**
    * Shows a Reset Sim button at the top of the 3D view. The callback reinitializes the
    * RL simulation. Leave this unset for the real robot so the control stays hidden.
    */
   public void setResetSimulationCallback(Runnable resetSimulationCallback)
   {
      this.resetSimulationCallback = resetSimulationCallback;
   }

   /**
    * Enables teleporting the robot in simulation with {@link RDXTeleportRobotTool}: hold the key, place the mid-feet goal on the
    * terrain, release to call {@code teleportSimulationCallback}, which resets the simulation with the robot there. Call before
    * {@link #create}. Leave this unset for the real robot.
    *
    * @param groundTruthTerrain the terrain the simulation collides with, which the goal snaps to
    */
   public void setTeleportSimulationCallback(Supplier<? extends TerrainObject3D> groundTruthTerrain, Consumer<Pose3DReadOnly> teleportSimulationCallback)
   {
      this.teleportGroundTruthTerrain = groundTruthTerrain;
      this.teleportSimulationCallback = teleportSimulationCallback;
   }
}
