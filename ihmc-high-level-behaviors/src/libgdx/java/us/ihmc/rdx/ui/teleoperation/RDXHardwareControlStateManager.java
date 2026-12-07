package us.ihmc.rdx.ui.teleoperation;

import controller_msgs.EStopMasterGainCommandMessage;
import controller_msgs.EStopMasterGainStatusMessage;
import controller_msgs.GoHomeMessage;
import controller_msgs.HighLevelStateChangeStatusMessage;
import controller_msgs.HighLevelStateMessage;
import controller_msgs.RLModelSelectionMessage;
import controller_msgs.RLPolicyState;
import controller_msgs.ReinitializeStateEstimatorMessage;
import imgui.ImGui;
import com.badlogic.gdx.graphics.Color;
import imgui.flag.ImGuiCol;
import imgui.flag.ImGuiHoveredFlags;
import imgui.flag.ImGuiStyleVar;
import imgui.type.ImBoolean;
import imgui.type.ImDouble;
import imgui.type.ImInt;
import us.ihmc.avatar.ros2.ROS2ControllerHelper;
import us.ihmc.communication.HumanoidControllerAPI;
import us.ihmc.humanoidRobotics.communication.packets.dataobjects.HighLevelControllerName;
import us.ihmc.humanoidRobotics.communication.packets.walking.HumanoidBodyPart;
import us.ihmc.log.LogTools;
import us.ihmc.rdx.imgui.ImGuiTools;
import us.ihmc.rdx.imgui.ImGuiUniqueLabelMap;
import us.ihmc.rdx.ui.RDXBaseUI;
import us.ihmc.tools.Timer;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Locale;

public class RDXHardwareControlStateManager
{
   protected final ImGuiUniqueLabelMap labels = new ImGuiUniqueLabelMap(getClass());
   protected final ROS2ControllerHelper controllerHelper;
   protected final Timer estopMasterGainStatusTimer = new Timer();
   protected final ImBoolean estop = new ImBoolean();
   protected final ImDouble desiredMasterGain = new ImDouble();
   protected final EStopMasterGainCommandMessage hardwareCommandMessage = new EStopMasterGainCommandMessage();
   protected final EStopMasterGainStatusMessage hardwareStatusMessage = new EStopMasterGainStatusMessage();
   protected final ImInt desiredRLModel = new ImInt();
   protected String[] rlModelNames = new String[0];
   protected HighLevelControllerName currentHighLevelState = null;
   private volatile ControllerStateReport controllerStateReport = null;
   /** The model picked under RL policy, which Set sends, or -1 when none is picked */
   private int pickedRLModel = -1;
   /** Last model reported by the controller via {@link RLPolicyState}, not the local combo selection. */
   protected String controllerRLModelName = null;

   public RDXHardwareControlStateManager(ROS2ControllerHelper controllerHelper)
   {
      this.controllerHelper = controllerHelper;

      controllerHelper.subscribeToControllerViaVolatileCallback(EStopMasterGainStatusMessage.class, message ->
      {
         hardwareStatusMessage.set(message);
         consumeHardwareStatusMessage(hardwareStatusMessage);

         estopMasterGainStatusTimer.reset();
      });
      // Transitions arrive right away on the main topic. The controller also reports the state it is in periodically,
      // which the low frequency topic carries, so the state shown here recovers from a missed transition, a controller
      // restart, or this UI starting after the last transition.
      controllerHelper.subscribeToControllerViaVolatileCallback(HighLevelStateChangeStatusMessage.class, this::consumeHighLevelStateChangeStatusMessage);
      controllerHelper.subscribeViaVolatileCallback(robotName -> HumanoidControllerAPI.getLowFrequencyTopic(HighLevelStateChangeStatusMessage.class, robotName),
                                                    this::consumeHighLevelStateChangeStatusMessage);
      controllerHelper.subscribeToControllerViaVolatileCallback(RLPolicyState.class, this::consumeRLPolicyStateMessage);
      controllerHelper.subscribeViaVolatileCallback(robotName -> HumanoidControllerAPI.getLowFrequencyTopic(RLPolicyState.class, robotName),
                                                    this::consumeRLPolicyStateMessage);
   }

   protected void consumeHighLevelStateChangeStatusMessage(HighLevelStateChangeStatusMessage message)
   {
      HighLevelControllerName endState = HighLevelControllerName.fromByte(message.getEndHighLevelControllerName());
      if (endState == null)
         return;

      // A controller from before the requestable states were added sends none: then nothing is greyed out
      EnumSet<HighLevelControllerName> requestable = null;
      if (!message.getRequestableHighLevelControllerNames().isEmpty())
      {
         requestable = EnumSet.noneOf(HighLevelControllerName.class);
         for (int i = 0; i < message.getRequestableHighLevelControllerNames().size(); i++)
         {
            HighLevelControllerName state = HighLevelControllerName.fromByte(message.getRequestableHighLevelControllerNames().get(i));
            if (state != null)
               requestable.add(state);
         }
      }
      // One object, so the render thread never sees the state of one message with the requestable states of another
      controllerStateReport = new ControllerStateReport(endState, requestable);
      currentHighLevelState = endState;
   }

   /** The controller state and the states it accepts a request for from it, or {@code null} for all. */
   protected record ControllerStateReport(HighLevelControllerName state, EnumSet<HighLevelControllerName> requestableStates)
   {
      boolean isRequestable(HighLevelControllerName target)
      {
         return requestableStates == null || requestableStates.contains(target);
      }
   }

   protected void consumeRLPolicyStateMessage(RLPolicyState rlPolicyState)
   {
      int availableModelCount = Math.min(Byte.toUnsignedInt(rlPolicyState.getNumAvailableModels()), rlPolicyState.getAvailableModels().size());
      if (availableModelCount <= 0)
      {
         rlModelNames = new String[0];
         desiredRLModel.set(0);
         controllerRLModelName = null;
         return;
      }

      String[] modelNames = new String[availableModelCount];
      for (int i = 0; i < availableModelCount; i++)
      {
         String modelName = rlPolicyState.getAvailableModels().get(i).toString();
         modelNames[i] = (modelName == null || modelName.isEmpty()) ? "Model %d".formatted(i) : modelName;
      }
      rlModelNames = modelNames;

      // Always mirror the controller's active model so UI stays correct after controller-side switches
      // (e.g. standup -> walking handoff), not only on first receive / catalog changes.
      int currentModel = Byte.toUnsignedInt(rlPolicyState.getCurrentModel());
      if (currentModel >= 0 && currentModel < rlModelNames.length)
      {
         desiredRLModel.set(currentModel);
         controllerRLModelName = rlModelNames[currentModel];
      }
      else if (desiredRLModel.get() >= rlModelNames.length)
         desiredRLModel.set(rlModelNames.length - 1);
   }

   protected void consumeHardwareStatusMessage(EStopMasterGainStatusMessage hardwareStatusMessage)
   {
      estop.set(hardwareStatusMessage.getIsEstopped());
      desiredMasterGain.set(hardwareStatusMessage.getCurrentMasterGain());
   }

   public void renderImGuiWidgets()
   {
      if (estopMasterGainStatusTimer.isRunning(1.0))
      {
         ImGui.pushStyleColor(ImGuiCol.CheckMark, ImGuiTools.DARK_RED);
         ImGui.pushStyleColor(ImGuiCol.Text, ImGuiTools.DARK_RED);
         boolean changed = ImGui.checkbox(labels.get("SOFT-E-STOP"), estop);
         ImGui.sameLine();
         ImGui.setNextItemWidth(ImGui.getColumnWidth());
         changed |= ImGuiTools.sliderDouble(labels.getHidden("Master Gain"), desiredMasterGain, 0.0, 1.0, "Master Gain: %.2f");
         boolean servoRobot = ImGui.button(labels.get("Servo Robot"));
         changed |= servoRobot;
         ImGui.sameLine();
         boolean unservoSlowly = ImGui.button(labels.get("Unservo Slowly"));
         changed |= unservoSlowly;
         ImGui.popStyleColor(2);

         if (changed)
         {
            hardwareCommandMessage.setEstop(estop.get());
            hardwareCommandMessage.setDesiredMasterGain(desiredMasterGain.get());
            hardwareCommandMessage.setServoRobot(servoRobot);
            hardwareCommandMessage.setUnservoQuickly(unservoSlowly);
            controllerHelper.publishToController(hardwareCommandMessage);
         }
      }

      renderControllerStateWidgets();
   }

   /** The states offered under Switch to, in the order shown when all are available. */
   protected HighLevelControllerName[] getSwitchTargets()
   {
      return new HighLevelControllerName[] {HighLevelControllerName.WALKING,
                                            HighLevelControllerName.RL_CONTROL,
                                            HighLevelControllerName.FREEZE_STATE,
                                            HighLevelControllerName.STAND_PREP_STATE,
                                            HighLevelControllerName.GROUND_PREP_STATE,
                                            HighLevelControllerName.STAND_TRANSITION_STATE,
                                            HighLevelControllerName.EXIT_WALKING,
                                            HighLevelControllerName.EXIT_RL,
                                            HighLevelControllerName.CALIBRATION};
   }

   /**
    * The controller state as a colored chip, then a button for each state to switch to. States the controller does not accept a
    * request for from the current state are disabled and come last, with a note saying why.
    */
   protected void renderControllerStateWidgets()
   {
      ControllerStateReport report = controllerStateReport;
      // Before the first report, show the state an app set, e.g. the one a simulation starts in
      HighLevelControllerName state = report == null ? currentHighLevelState : report.state();

      float widgetStartX = ImGui.getCursorPosX() + ImGuiTools.calcTextSizeX("Controller") + 3.0f * ImGui.getStyle().getItemSpacingX();
      ImGui.alignTextToFramePadding();
      ImGui.text("Controller");
      ImGui.sameLine();
      ImGui.setCursorPosX(widgetStartX);
      String chipText = state == null ? "UNKNOWN" : getDisplayName(state).toUpperCase(Locale.ROOT);
      renderStateChip(chipText, getStateChipColor(state));
      if (state == null)
         ImGuiTools.previousWidgetTooltip("No state report from the controller yet. Is the controller running?");
      ImGui.sameLine();
      ImGui.textDisabled("Switch to:");

      List<HighLevelControllerName> available = new ArrayList<>();
      List<HighLevelControllerName> unavailable = new ArrayList<>();
      for (HighLevelControllerName target : getSwitchTargets())
      {
         if (target == state)
            continue;
         if (report == null || report.isRequestable(target))
            available.add(target);
         else
            unavailable.add(target);
      }

      ImGui.sameLine();
      float switchStartX = ImGui.getCursorPosX();
      float rightEdge = ImGui.getWindowContentRegionMaxX();
      boolean first = true;
      for (int i = 0; i < available.size() + unavailable.size(); i++)
      {
         boolean enabled = i < available.size();
         HighLevelControllerName target = enabled ? available.get(i) : unavailable.get(i - available.size());
         String label = getDisplayName(target);
         float buttonWidth = ImGuiTools.calcTextSizeX(label) + 2.0f * ImGui.getStyle().getFramePaddingX();
         if (!first)
         {
            ImGui.sameLine();
            if (ImGui.getCursorPosX() + buttonWidth > rightEdge)
            {
               ImGui.newLine();
               ImGui.setCursorPosX(switchStartX);
            }
         }
         first = false;

         ImGui.beginDisabled(!enabled);
         if (ImGui.button(labels.get(label)))
         {
            RDXBaseUI.pushNotification("Requesting %s...".formatted(label));
            sendHighLevelStateRequest(target);
         }
         ImGui.endDisabled();
         if (!enabled && ImGui.isItemHovered(ImGuiHoveredFlags.AllowWhenDisabled))
            ImGui.setTooltip("The controller does not switch to %s from %s".formatted(label, chipText));
      }

      if (!unavailable.isEmpty())
      {
         ImGui.setCursorPosX(switchStartX);
         ImGui.textDisabled("Greyed out: not reachable from " + chipText);
      }

      renderRLPolicyWidgets(widgetStartX);
   }

   private static void renderStateChip(String text, int color)
   {
      ImGui.pushStyleColor(ImGuiCol.Button, color);
      ImGui.pushStyleColor(ImGuiCol.ButtonHovered, color);
      ImGui.pushStyleColor(ImGuiCol.ButtonActive, color);
      ImGui.pushStyleColor(ImGuiCol.Text, ImGuiTools.WHITE);
      ImGui.pushStyleVar(ImGuiStyleVar.FrameRounding, ImGui.getFrameHeight() / 2.0f);
      ImGui.button(text + "##controllerStateChip");
      ImGui.popStyleVar();
      ImGui.popStyleColor(4);
   }

   /** Green while a controller holds the robot up, amber in between, grey when off, red when falling. */
   private static int getStateChipColor(HighLevelControllerName state)
   {
      if (state == null)
         return CHIP_GREY;
      return switch (state)
      {
         case WALKING, RL_CONTROL -> CHIP_GREEN;
         case FALLING_STATE -> CHIP_RED;
         case DO_NOTHING_BEHAVIOR, FREEZE_STATE, CALIBRATION, DIAGNOSTICS -> CHIP_GREY;
         default -> CHIP_AMBER;
      };
   }

   private static final int CHIP_GREEN = new Color(0.10f, 0.60f, 0.50f, 1.0f).toIntBits();
   private static final int CHIP_AMBER = new Color(0.80f, 0.50f, 0.05f, 1.0f).toIntBits();
   private static final int CHIP_GREY = new Color(0.35f, 0.35f, 0.38f, 1.0f).toIntBits();
   private static final int CHIP_RED = new Color(0.75f, 0.10f, 0.10f, 1.0f).toIntBits();

   /** The state in operator words, in Title Case: "Stand Prep", not STAND_PREP_STATE. */
   public static String getDisplayName(HighLevelControllerName state)
   {
      return switch (state)
      {
         case DO_NOTHING_BEHAVIOR -> "Do Nothing";
         case STAND_PREP_STATE -> "Stand Prep";
         case STAND_READY -> "Stand Ready";
         case FREEZE_STATE -> "Freeze";
         case STAND_TRANSITION_STATE -> "Stand Transition";
         case WALKING -> "Walking";
         case EXIT_WALKING -> "Exit Walking";
         case DIAGNOSTICS -> "Diagnostics";
         case CALIBRATION -> "Calibration";
         case FALLING_STATE -> "Falling";
         case RL_CONTROL -> "RL Control";
         case EXIT_RL -> "Exit RL";
         case RL_TRANSITION_STATE -> "RL Transition";
         case GROUND_PREP_STATE -> "Ground Prep";
         default ->
         {
            String[] words = state.name().replace("_STATE", "").toLowerCase(Locale.ROOT).split("_");
            StringBuilder name = new StringBuilder();
            for (String word : words)
            {
               if (!name.isEmpty())
                  name.append(' ');
               name.append(Character.toUpperCase(word.charAt(0))).append(word.substring(1));
            }
            yield name.toString();
         }
      };
   }

   public void sendHighLevelStateRequest(HighLevelControllerName state)
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(state.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   /**
    * The submenu a policy is listed under in the RL policy list, such as "mimic", or {@code null} to list it at the top level.
    */
   protected String getRLPolicySubmenu(String modelName)
   {
      return null;
   }

   /**
    * Whether the policy is offered in the RL policy list. A hidden policy is still shown as the current one when the controller
    * has it.
    */
   protected boolean isListedRLPolicy(String modelName)
   {
      return true;
   }

   /** The policy's name in the RL policy list, within its submenu. */
   protected String getRLPolicyDisplayName(String modelName)
   {
      return modelName;
   }

   private String getRLPolicyLabel(int modelIndex)
   {
      if (modelIndex < 0 || modelIndex >= rlModelNames.length)
         return "";
      String submenu = getRLPolicySubmenu(rlModelNames[modelIndex]);
      String name = getRLPolicyDisplayName(rlModelNames[modelIndex]);
      return submenu == null ? name : submenu + " - " + name;
   }

   /**
    * The RL policy row under the controller states. Picking a policy only stages it: Set sends it, so a slip of the mouse never
    * changes the policy. The controller takes it in any state, and uses it the next time it is in RL control.
    */
   protected void renderRLPolicyWidgets(float widgetStartX)
   {
      ImGui.alignTextToFramePadding();
      ImGui.text("RL policy");
      ImGui.sameLine();
      ImGui.setCursorPosX(widgetStartX);

      if (rlModelNames.length == 0)
      {
         ImGui.textDisabled("No policies reported by the controller yet");
         return;
      }

      // Until the operator picks one, the list shows the policy the controller has
      int controllerModel = desiredRLModel.get();
      if (pickedRLModel < 0 || pickedRLModel >= rlModelNames.length)
         pickedRLModel = -1;
      boolean picked = pickedRLModel >= 0 && pickedRLModel != controllerModel;
      int shownModel = picked ? pickedRLModel : controllerModel;

      ImGui.setNextItemWidth(260.0f);
      if (ImGui.beginCombo(labels.getHidden("RL policy"), getRLPolicyLabel(shownModel)))
      {
         // Top-level policies first, then one submenu per group, in the controller's order
         List<String> submenus = new ArrayList<>();
         for (int i = 0; i < rlModelNames.length; i++)
         {
            if (!isListedRLPolicy(rlModelNames[i]))
               continue;
            String submenu = getRLPolicySubmenu(rlModelNames[i]);
            if (submenu == null)
            {
               if (ImGui.selectable(getRLPolicyDisplayName(rlModelNames[i]) + "##rlPolicy" + i, i == shownModel))
                  pickedRLModel = i;
            }
            else if (!submenus.contains(submenu))
            {
               submenus.add(submenu);
            }
         }
         for (String submenu : submenus)
         {
            if (ImGui.beginMenu(submenu + "##rlPolicySubmenu"))
            {
               for (int i = 0; i < rlModelNames.length; i++)
               {
                  if (isListedRLPolicy(rlModelNames[i])
                      && submenu.equals(getRLPolicySubmenu(rlModelNames[i]))
                      && ImGui.menuItem(getRLPolicyDisplayName(rlModelNames[i]) + "##rlPolicy" + i, "", i == shownModel))
                  {
                     pickedRLModel = i;
                     ImGui.closeCurrentPopup();
                  }
               }
               ImGui.endMenu();
            }
         }
         ImGui.endCombo();
      }
      picked = pickedRLModel >= 0 && pickedRLModel != controllerModel;

      ImGui.sameLine();
      ImGui.beginDisabled(!picked);
      if (ImGui.button(labels.get("Set")))
      {
         desiredRLModel.set(pickedRLModel);
         sendRLModelSelectionRequest();
         RDXBaseUI.pushNotification("Setting RL policy " + getRLPolicyLabel(pickedRLModel) + "...");
         pickedRLModel = -1;
      }
      ImGui.endDisabled();
      if (ImGui.isItemHovered(ImGuiHoveredFlags.AllowWhenDisabled))
         ImGui.setTooltip(picked ? "Sends the picked policy to the controller" : "Pick a policy other than the one in use first");

      if (picked)
      {
         ImGui.sameLine();
         if (ImGui.button(labels.get("Cancel")))
            pickedRLModel = -1;
      }
   }

   /** Robot specific sections drawn after Locomotion, such as Mimic. */
   public void renderSectionsAfterLocomotion()
   {
   }

   /** What STOP ALL stops besides walking and trajectories, such as a mimic. */
   public void stopAll()
   {
   }

   /**
    * Commands shown in the teleoperation Whole-Body header, lined up at {@code widgetStartX}.
    * Subclasses add robot specific commands after these.
    */
   public void renderWholeBodyCommandWidgets(float widgetStartX)
   {
      ImGui.text("Command:");
      ImGui.sameLine();
      ImGui.setCursorPosX(widgetStartX);
      if (ImGui.button(labels.get("Home")))
         sendHomePose();
   }

   /** Called after the home pose is sent, so widgets can show the home values as their desired values */
   private Runnable homePoseSentListener = () -> { };

   public void setHomePoseSentListener(Runnable homePoseSentListener)
   {
      this.homePoseSentListener = homePoseSentListener;
   }

   public void sendHomePose()
   {
      double trajectoryTime = 3.0;

      GoHomeMessage homeLeftArm = new GoHomeMessage();
      homeLeftArm.setHumanoidBodyPart(GoHomeMessage.HUMANOID_BODY_PART_ARM);
      homeLeftArm.setRobotSide(GoHomeMessage.ROBOT_SIDE_LEFT);
      homeLeftArm.setTrajectoryTime(trajectoryTime);
      controllerHelper.publishToController(homeLeftArm);

      GoHomeMessage homeRightArm = new GoHomeMessage();
      homeRightArm.setHumanoidBodyPart(GoHomeMessage.HUMANOID_BODY_PART_ARM);
      homeRightArm.setRobotSide(GoHomeMessage.ROBOT_SIDE_RIGHT);
      homeRightArm.setTrajectoryTime(trajectoryTime);
      controllerHelper.publishToController(homeRightArm);

      GoHomeMessage homePelvis = new GoHomeMessage();
      homePelvis.setHumanoidBodyPart(GoHomeMessage.HUMANOID_BODY_PART_PELVIS);
      homePelvis.setTrajectoryTime(trajectoryTime);
      controllerHelper.publishToController(homePelvis);

      GoHomeMessage homeChest = new GoHomeMessage();
      homeChest.setHumanoidBodyPart(GoHomeMessage.HUMANOID_BODY_PART_CHEST);
      homeChest.setTrajectoryTime(trajectoryTime);
      controllerHelper.publishToController(homeChest);

      GoHomeMessage homeHead = new GoHomeMessage();
      homeHead.setHumanoidBodyPart(HumanoidBodyPart.HEAD.toByte());
      homeHead.setTrajectoryTime(trajectoryTime);
      controllerHelper.publishToController(homeHead);

      RDXBaseUI.pushNotification("Commanding home pose...");
      homePoseSentListener.run();
   }

   public void sendRLModelSelectionRequest()
   {
      int selectedModelIndex = desiredRLModel.get();
      if (rlModelNames.length > 0)
         selectedModelIndex = Math.max(0, Math.min(selectedModelIndex, rlModelNames.length - 1));

      RLModelSelectionMessage modelSelectionMessage = new RLModelSelectionMessage();
      modelSelectionMessage.setDesiredModel((byte) selectedModelIndex);
      modelSelectionMessage.setExecuteDesiredModel(true);
      controllerHelper.publishToController(modelSelectionMessage);
   }

   public void sendReinitializeEstimatorToWorldOrigin()
   {
      ReinitializeStateEstimatorMessage message = new ReinitializeStateEstimatorMessage();
      message.setRequestReinitialize(true);
      message.setReinitializeToWorldOrigin(true);
      controllerHelper.publishToController(message);
      RDXBaseUI.pushNotification("Reinitializing state estimator to world origin...");
   }


   public HighLevelControllerName getCurrentHighLevelState()
   {
      return currentHighLevelState;
   }

   public String getCurrentRLModelName()
   {
      return controllerRLModelName;
   }

   public String getDesiredRLModelName()
   {
      int index = desiredRLModel.get();
      if (rlModelNames.length == 0 || index < 0 || index >= rlModelNames.length)
         return null;
      return rlModelNames[index];
   }


   public boolean selectRLModelByName(String modelName)
   {
      if (modelName == null)
         return false;

      for (int i = 0; i < rlModelNames.length; i++)
      {
         if (modelName.equals(rlModelNames[i]))
         {
            desiredRLModel.set(i);
            sendRLModelSelectionRequest();
            return true;
         }
      }
      LogTools.warn("Requested RL model is not in the controller catalog: {}", modelName);
      return false;
   }

   public void sendRLTransitionRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.RL_TRANSITION_STATE.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendExitRLRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.EXIT_RL.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendStandPrepRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.STAND_PREP_STATE.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendGroundPrepRequest()
   {
      sendGroundPrepRequest(0.0);
   }

   /**
    * Requests ground prep. {@code trajectoryTimeSeconds <= 0} keeps the controller default duration.
    */
   public void sendGroundPrepRequest(double trajectoryTimeSeconds)
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.GROUND_PREP_STATE.toByte());
      highLevelStateMessage.setTrajectoryTime(trajectoryTimeSeconds);
      controllerHelper.publishToController(highLevelStateMessage);
   }

   /**
    * Sets the next ground-prep spline duration without requesting a state change.
    */
   public void sendGroundPrepTrajectoryDuration(double trajectoryTimeSeconds)
   {
      HighLevelControllerName state = currentHighLevelState != null ? currentHighLevelState : HighLevelControllerName.GROUND_PREP_STATE;
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(state.toByte());
      highLevelStateMessage.setTrajectoryTime(trajectoryTimeSeconds);
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendStandPrepTransitionRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.STAND_TRANSITION_STATE.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendFreezeRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.FREEZE_STATE.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendDoNothingRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.DO_NOTHING_BEHAVIOR.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendExitWalkingRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.EXIT_WALKING.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendRLRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.RL_CONTROL.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void sendWalkingRequest()
   {
      HighLevelStateMessage highLevelStateMessage = new HighLevelStateMessage();
      highLevelStateMessage.setHighLevelControllerName(HighLevelControllerName.WALKING.toByte());
      controllerHelper.publishToController(highLevelStateMessage);
   }

   public void update()
   {
   }

   public void destroy()
   {
   }
}
