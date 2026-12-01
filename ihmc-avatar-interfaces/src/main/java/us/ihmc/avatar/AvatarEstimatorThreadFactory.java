package us.ihmc.avatar;

import controller_msgs.ControllerCrashNotificationPacket;
import controller_msgs.ReinitializeStateEstimatorMessage;
import controller_msgs.RequestWristForceSensorCalibrationPacket;
import controller_msgs.RobotConfigurationData;
import us.ihmc.avatar.drcRobot.DRCRobotModel;
import us.ihmc.avatar.initialSetup.RobotInitialSetup;
import us.ihmc.commonWalkingControlModules.barrierScheduler.context.HumanoidRobotContextData;
import us.ihmc.commonWalkingControlModules.barrierScheduler.context.HumanoidRobotContextDataFactory;
import us.ihmc.commonWalkingControlModules.barrierScheduler.context.HumanoidRobotContextJointData;
import us.ihmc.commonWalkingControlModules.controllerCore.command.lowLevel.LowLevelOneDoFJointDesiredDataHolder;
import us.ihmc.commonWalkingControlModules.highLevelHumanoidControl.factories.ContactableBodiesFactory;
import us.ihmc.commons.Conversions;
import us.ihmc.commons.lists.PairList;
import us.ihmc.communication.HumanoidControllerAPI;
import us.ihmc.communication.HumanoidROS2Topic;
import us.ihmc.communication.controllerAPI.ControllerAPI;
import us.ihmc.concurrent.runtime.barrierScheduler.implicitContext.BarrierScheduler;
import us.ihmc.euclid.geometry.LineSegment2D;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.tuple2D.Point2D;
import us.ihmc.graphicsDescription.yoGraphics.YoGraphicsListRegistry;
import us.ihmc.humanoidRobotics.bipedSupportPolygons.ContactableFoot;
import us.ihmc.humanoidRobotics.communication.subscribers.PelvisPoseCorrectionCommunicatorInterface;
import us.ihmc.humanoidRobotics.model.CenterOfPressureDataHolder;
import us.ihmc.jros2.AsyncROS2Node;
import us.ihmc.jros2.ROS2Publisher;
import us.ihmc.jros2.ROS2Topic;
import us.ihmc.mecano.multiBodySystem.interfaces.FloatingJointBasics;
import us.ihmc.mecano.multiBodySystem.interfaces.OneDoFJointBasics;
import us.ihmc.mecano.multiBodySystem.interfaces.RigidBodyBasics;
import us.ihmc.robotModels.FullHumanoidRobotModel;
import us.ihmc.robotics.MultiBodySystemMissingTools;
import us.ihmc.robotics.robotSide.RobotSide;
import us.ihmc.robotics.robotSide.SegmentDependentList;
import us.ihmc.robotics.robotSide.SideDependentList;
import us.ihmc.robotics.sensors.CenterOfMassDataHolder;
import us.ihmc.robotics.sensors.FootSwitchFactory;
import us.ihmc.robotics.sensors.FootSwitchInterface;
import us.ihmc.robotics.sensors.ForceSensorDataHolder;
import us.ihmc.robotics.sensors.ForceSensorDataHolderReadOnly;
import us.ihmc.robotics.sensors.ForceSensorDataReadOnly;
import us.ihmc.robotics.sensors.ForceSensorDefinition;
import us.ihmc.robotics.sensors.IMUDefinition;
import us.ihmc.sensorProcessing.communication.producers.RobotConfigurationDataPublisher;
import us.ihmc.sensorProcessing.communication.producers.RobotConfigurationDataPublisherFactory;
import us.ihmc.sensorProcessing.model.RobotMotionStatusHolder;
import us.ihmc.sensorProcessing.outputData.JointDesiredOutputWriter;
import us.ihmc.sensorProcessing.parameters.HumanoidRobotSensorInformation;
import us.ihmc.sensorProcessing.sensorProcessors.RobotJointLimitWatcher;
import us.ihmc.sensorProcessing.sensorProcessors.SensorOutputMapReadOnly;
import us.ihmc.sensorProcessing.simulatedSensors.SensorDataContext;
import us.ihmc.sensorProcessing.simulatedSensors.SensorReader;
import us.ihmc.sensorProcessing.simulatedSensors.SensorReaderFactory;
import us.ihmc.sensorProcessing.stateEstimation.IMUSensorReadOnly;
import us.ihmc.sensorProcessing.stateEstimation.StateEstimatorParameters;
import us.ihmc.simulationConstructionSetTools.util.HumanoidFloatingRootJointRobot;
import us.ihmc.stateEstimation.ekf.HumanoidRobotEKFWithSimpleJoints;
import us.ihmc.stateEstimation.ekf.LeggedRobotEKF;
import us.ihmc.stateEstimation.humanoid.StateEstimatorController;
import us.ihmc.stateEstimation.humanoid.StateEstimatorControllerFactory;
import us.ihmc.stateEstimation.humanoid.kinematicsBasedStateEstimation.DRCKinematicsBasedStateEstimator;
import us.ihmc.stateEstimation.humanoid.kinematicsBasedStateEstimation.ForceSensorStateUpdater;
import us.ihmc.stateEstimation.humanoid.kinematicsBasedStateEstimation.KinematicsBasedStateEstimatorFactory;
import us.ihmc.stateEstimation.invariantEstimator.FootSwitchContactProbabilityProvider;
import us.ihmc.stateEstimation.invariantEstimator.InvariantContactSource;
import us.ihmc.stateEstimation.invariantEstimator.InvariantEKFStateEstimator;
import us.ihmc.stateEstimation.invariantEstimator.InvariantMainStateEstimator;
import us.ihmc.stateEstimation.jointLevel.ProprioceptivePreFilter;
import us.ihmc.stateEstimation.jointLevel.ProprioceptivePreFilterFactory;
import us.ihmc.tools.factories.FactoryTools;
import us.ihmc.tools.factories.OptionalFactoryField;
import us.ihmc.tools.factories.RequiredFactoryField;
import us.ihmc.wholeBodyController.RobotContactPointParameters;
import us.ihmc.wholeBodyController.WholeBodyControllerParameters;
import us.ihmc.wholeBodyController.parameters.ParameterLoaderHelper;
import us.ihmc.yoVariables.exceptions.IllegalOperationException;
import us.ihmc.yoVariables.registry.YoRegistry;
import us.ihmc.yoVariables.variable.YoBoolean;

import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collection;
import java.util.Collections;
import java.util.List;
import java.util.function.BooleanSupplier;

public class AvatarEstimatorThreadFactory
{
   private final YoRegistry estimatorRegistry = new YoRegistry("DRCEstimatorThread");

   // Required fields -----------------------------------------------
   private final RequiredFactoryField<Double> gravityField = new RequiredFactoryField<>("gravity");
   private final RequiredFactoryField<HumanoidRobotContextDataFactory> humanoidRobotContextDataFactoryField = new RequiredFactoryField<>(
         "humanoidRobotContextDataFactory");
   private final RequiredFactoryField<FullHumanoidRobotModel> estimatorFullRobotModelField = new RequiredFactoryField<>("estimatorFullRobotModel");
   private final RequiredFactoryField<StateEstimatorParameters> stateEstimatorParametersField = new RequiredFactoryField<>("stateEstimatorParameters");
   private final RequiredFactoryField<SensorReaderFactory> sensorReaderFactoryField = new RequiredFactoryField<>("sensorReaderFactory");
   private final RequiredFactoryField<RobotContactPointParameters<RobotSide>> contactPointParametersField = new RequiredFactoryField<>("contactPointParameters");
   private final RequiredFactoryField<HumanoidRobotSensorInformation> sensorInformationField = new RequiredFactoryField<>("sensorInformation");
   private final RequiredFactoryField<WholeBodyControllerParameters<RobotSide>> controllerParametersField = new RequiredFactoryField<>("controllerParameters");

   // Optional fields -----------------------------------------------
   private final OptionalFactoryField<YoGraphicsListRegistry> yoGraphicsListRegistryField = new OptionalFactoryField<>("yoGraphicsListRegistry");
   private final OptionalFactoryField<StateEstimatorController> mainStateEstimatorField = new OptionalFactoryField<>("mainEstimatorController");
   private final OptionalFactoryField<PairList<BooleanSupplier, StateEstimatorController>> secondaryStateEstimatorsField = new OptionalFactoryField<>(
         "secondaryEstimatorControllers");
   private final OptionalFactoryField<List<StateEstimatorControllerFactory>> secondaryStateEstimatorFactoriesField = new OptionalFactoryField<>(
         "secondaryEstimatorControllerFactories");
   private final OptionalFactoryField<RobotConfigurationDataPublisher> robotConfigurationDataPublisherField = new OptionalFactoryField<>(
         "robotConfigurationDataPublisher");
   private final OptionalFactoryField<PelvisPoseCorrectionCommunicatorInterface> externalPelvisPoseSubscriberField = new OptionalFactoryField<>(
         "externalPelvisPoseSubscriberField");
   private final OptionalFactoryField<AsyncROS2Node> asyncROS2NodeField = new OptionalFactoryField<>("asyncROS2Node");
   private final OptionalFactoryField<HumanoidROS2Topic<?>> outputTopicField = new OptionalFactoryField<>("outputTopic");
   private final OptionalFactoryField<HumanoidROS2Topic<?>> inputTopicField = new OptionalFactoryField<>("inputTopic");
   private final OptionalFactoryField<SensorDataContext> sensorDataContextField = new OptionalFactoryField<>("sensorDataContext");
   private final OptionalFactoryField<HumanoidRobotContextData> humanoidRobotContextDataField = new OptionalFactoryField<>("humanoidRobotContextData");
   private final OptionalFactoryField<HumanoidRobotContextJointData> humanoidRobotContextJointDataField = new OptionalFactoryField<>(
         "humanoidRobotContextJointData");
   private final OptionalFactoryField<LowLevelOneDoFJointDesiredDataHolder> desiredJointDataHolderField = new OptionalFactoryField<>("desiredJointDataHolder");
   private final OptionalFactoryField<FloatingJointBasics> rootJointField = new OptionalFactoryField<>("rootJoint");
   private final OptionalFactoryField<OneDoFJointBasics[]> oneDoFJointsField = new OptionalFactoryField<>("oneDoFJoints");
   private final OptionalFactoryField<OneDoFJointBasics[]> controllableOneDoFJointsField = new OptionalFactoryField<>("controllableOneDoFJoints");
   private final OptionalFactoryField<RobotMotionStatusHolder> robotMotionStatusFromControllerField = new OptionalFactoryField<>(
         "robotMotionStatusFromController");
   private final OptionalFactoryField<CenterOfPressureDataHolder> centerOfPressureDataHolderFromControllerField = new OptionalFactoryField<>(
         "centerOfPressureDataHolderFromController");
   private final OptionalFactoryField<ForceSensorDataHolder> forceSensorDataHolderField = new OptionalFactoryField<>("forceSensorDataHolder");
   private final OptionalFactoryField<CenterOfMassDataHolder> centerOfMassDataHolderField = new OptionalFactoryField<>("centerOfMassDataHolder");
   private final OptionalFactoryField<ForceSensorDefinition[]> forceSensorDefinitionsField = new OptionalFactoryField<>("forceSensorDefinitionsField");
   private final OptionalFactoryField<IMUDefinition[]> imuDefinitionsField = new OptionalFactoryField<>("imuDefinitions");
   private final OptionalFactoryField<ContactableBodiesFactory<RobotSide>> contactableBodiesFactoryField = new OptionalFactoryField<>("contactableBodiesFactory");
   private final OptionalFactoryField<SensorReader> sensorReaderField = new OptionalFactoryField<>("sensorReader");
   private final OptionalFactoryField<SensorOutputMapReadOnly> rawSensorOutputMapField = new OptionalFactoryField<>("rawSensorOutputMap");
   private final OptionalFactoryField<SensorOutputMapReadOnly> processedSensorOutputMapField = new OptionalFactoryField<>("processedSensorOutputMap");
   private final OptionalFactoryField<JointDesiredOutputWriter> jointDesiredOutputWriterField = new OptionalFactoryField<>("jointDesiredOutputWriter");
   /** When set, {@link #getMainStateEstimator()} builds the invariant InEKF main estimator instead of the DRC one. */
   private boolean useInvariantStateEstimator = false;
   /**
    * Off on hardware since 2026-11-05: against mocap, foot-referenced yaw seeding was the InEKF heading drift
    * (+44 deg over a 4 min walk with it, +6 deg without). Still switchable at runtime: invariantYawSeedingEnabled.
    */
   private boolean invariantEstimatorYawSeeding = false;
   /** With the invariant main estimator: also run the DRC estimator and fall back to it (InvariantWithFallbackStateEstimator). */
   private boolean invariantFallbackToDRC = false;
   /** Applied to every joint-level KF this factory builds (the boot source and a switchable counterpart), e.g. to install a per-tick pair-noise law. */
   private java.util.function.Consumer<us.ihmc.stateEstimation.jointLevel.JointLevelKFPreFilter> jointLevelKFConfigurator = null;
   /** Seconds of start-up standing over which the invariant filter estimates and then holds its accelerometer bias; NaN or <= 0 disables. */
   private double invariantStaticAccelerometerBiasWindow = Double.NaN;
   private us.ihmc.stateEstimation.invariantEstimator.InvariantGyroBiasSource invariantGyroBiasSource = us.ihmc.stateEstimation.invariantEstimator.InvariantGyroBiasSource.PROVIDER;
   /**
    * Source for the invariant main estimator's per-foot contact probability. Default
    * {@link InvariantContactSource#FOOT_SWITCHES}: the robot's production foot switches
    * ({@link StateEstimatorParameters#getFootSwitchFactories()} — joint-torque based on Alex), built here on
    * the estimator's own model and sensor stream exactly as the DRC estimator builds them, so the mechanism
    * is identical in simulation and on hardware. {@link InvariantContactSource#KINEMATIC_DETECTOR} uses the
    * estimator's built-in kinematic height detector, which reads sole heights through the estimator's own
    * base estimate — circular when the invariant filter is the main estimator; the foot switches are
    * independent of the base estimate.
    */
   private InvariantContactSource invariantContactSource = InvariantContactSource.FOOT_SWITCHES;

   /**
    * Creates a new factory to create {@link AvatarEstimatorThread}.
    * <p>
    * Example for configuring this factory:
    *
    * <pre>
    * AvatarEstimatorThreadFactory avatarEstimatorThreadFactory = new AvatarEstimatorThreadFactory();
    * avatarEstimatorThreadFactory.setROS2Info(asyncROS2Node, robotName);
    * avatarEstimatorThreadFactory.configureWithDRCRobotModel(robotModel);
    * avatarEstimatorThreadFactory.setSensorReaderFactory(sensorReaderFactory);
    * avatarEstimatorThreadFactory.setHumanoidRobotContextDataFactory(contextDataFactory);
    * avatarEstimatorThreadFactory.setExternalPelvisCorrectorSubscriber(pelvisPoseCorrectionCommunicator);
    * avatarEstimatorThreadFactory.setJointDesiredOutputWriter(simulationOutputWriter);
    * avatarEstimatorThreadFactory.setGravity(gravity);
    * AvatarEstimatorThread estimatorThread = avatarEstimatorThreadFactory.createAvatarEstimatorThread();
    * </pre>
    *
    * Where {@code robotModel} is an implementation of {@link DRCRobotModel}.
    * </p>
    */
   public AvatarEstimatorThreadFactory()
   {
   }

   /**
    * Configure this factory as follows:
    * <ul>
    * <li>Set the full-robot model using {@link DRCRobotModel#createFullRobotModel()}.
    * <li>Set the controller parameters using {@link DRCRobotModel}.
    * <li>Set the state estimator parameters using {@link DRCRobotModel#getStateEstimatorParameters()}.
    * <li>Set the sensor information using {@link DRCRobotModel#getSensorInformation()}.
    * <li>Set the contact point parameters using {@link DRCRobotModel#getContactPointParameters()}.
    * </ul>
    *
    * @param robotModel the robot model used to configure this factory.
    */
   public void configureWithDRCRobotModel(DRCRobotModel robotModel)
   {
      configureWithDRCRobotModel(robotModel, null);
   }

   public void configureWithDRCRobotModel(DRCRobotModel robotModel, RobotInitialSetup<HumanoidFloatingRootJointRobot> robotInitialSetup)
   {
      configureWithWholeBodyControllerParameters(robotModel);
      FullHumanoidRobotModel fullRobotModel = robotModel.createFullRobotModel();
      if (robotInitialSetup != null)
      {
         robotInitialSetup.initializeFullRobotModel(fullRobotModel);
      }
      setEstimatorFullRobotModel(fullRobotModel);
   }

   /**
    * Configure this factory as follows:
    * <ul>
    * <li>Set the controller parameters using {@link WholeBodyControllerParameters}.
    * <li>Set the state estimator parameters using
    * {@link WholeBodyControllerParameters#getStateEstimatorParameters()}.
    * <li>Set the sensor information using
    * {@link WholeBodyControllerParameters#getSensorInformation()}.
    * <li>Set the contact point parameters using
    * {@link WholeBodyControllerParameters#getContactPointParameters()}.
    * </ul>
    *
    * @param wholeBodyControllerParameters the parameters used to configure this factory.
    */
   public void configureWithWholeBodyControllerParameters(WholeBodyControllerParameters<RobotSide> wholeBodyControllerParameters)
   {
      setConrollerParameters(wholeBodyControllerParameters);
      setStateEstimatorParamters(wholeBodyControllerParameters.getStateEstimatorParameters());
      setSensorInformation(wholeBodyControllerParameters.getSensorInformation());
      setContactPointParameters(wholeBodyControllerParameters.getContactPointParameters());
   }

   /**
    * ROS 2 necessary information to create the real-time publisher/subscriber.
    *
    * @param ros2Node  the real-time node to create the publisher with.
    * @param robotName the name of the robot used to get the topic name generator, see
    *                  {@link HumanoidControllerAPI#getOutputTopic(String)} and
    *                  {@link HumanoidControllerAPI#getInputTopic(String)}.
    */
   public void setROS2Info(AsyncROS2Node ros2Node, String robotName)
   {
      setROS2Info(ros2Node, HumanoidControllerAPI.getOutputTopic(robotName), HumanoidControllerAPI.getInputTopic(robotName));
   }

   /**
    * ROS 2 necessary information to create the real-time publisher/subscriber.
    *
    * @param ros2Node    the real-time node to create the publisher with.
    * @param outputTopic the generator to use for creating the topic name for publishers.
    * @param inputTopic  the generator to use for creating the topic name for subscribers.
    */
   public void setROS2Info(AsyncROS2Node ros2Node, HumanoidROS2Topic<?> outputTopic, HumanoidROS2Topic<?> inputTopic)
   {
      asyncROS2NodeField.set(ros2Node);
      outputTopicField.set(outputTopic);
      inputTopicField.set(inputTopic);
   }

   /**
    * Sets the state estimator parameters used to configure things such as filters.
    *
    * @param stateEstimatorParameters the state estimator parameters.
    */
   public void setStateEstimatorParamters(StateEstimatorParameters stateEstimatorParameters)
   {
      stateEstimatorParametersField.set(stateEstimatorParameters);
   }

   /**
    * Sets the parameters required to load Yo parameters, see
    * {@link ParameterLoaderHelper#loadParameters(Object, WholeBodyControllerParameters, YoRegistry)}.
    *
    * @param controllerParameters the controller parameters.
    */
   public void setConrollerParameters(WholeBodyControllerParameters<RobotSide> controllerParameters)
   {
      controllerParametersField.set(controllerParameters);
   }

   /**
    * Optional: sets the subscriber to receive pelvis pose update from an external module that performs
    * localization.
    * <p>
    * This is used internally to the state estimator to slowly correct the drift on the estimated robot
    * position.
    * </p>
    *
    * @param externalPelvisPoseSubscriber the pelvis pose subscriber.
    */
   public void setExternalPelvisCorrectorSubscriber(PelvisPoseCorrectionCommunicatorInterface externalPelvisPoseSubscriber)
   {
      externalPelvisPoseSubscriberField.set(externalPelvisPoseSubscriber);
   }

   /**
    * Optional: sets the low-level output writer, this is rarely needed.
    *
    * @param jointDesiredOutputWriter the joint desired output writer.
    */
   public void setJointDesiredOutputWriter(JointDesiredOutputWriter jointDesiredOutputWriter)
   {
      if (jointDesiredOutputWriter != null)
         jointDesiredOutputWriterField.set(jointDesiredOutputWriter);
   }

   /**
    * Optional: adds a secondary state estimator to run in parallel to the main state estimator.
    *
    * @param secondaryStateEstimator the secondary state estimator.
    */
   public void addSecondaryStateEstimator(StateEstimatorController secondaryStateEstimator)
   {
      addSecondaryStateEstimators(() -> false, secondaryStateEstimator);
   }

   /**
    * Optional: adds a secondary state estimator factory to run in parallel to the main state estimator.
    *
    * @param secondaryStateEstimator the secondary state estimator.
    */
   public void addSecondaryStateEstimatorFactory(StateEstimatorControllerFactory secondaryStateEstimator)
   {
      getSecondaryStateEstimatorFactories().add(secondaryStateEstimator);
   }

   /**
    * Optional: adds a secondary state estimator to run in parallel to the main state estimator.
    *
    * @param reinitializeVariableName name of the {@link YoBoolean} to create that can be used via SCS
    *                                 to manually reinitilize the secondary state estimator.
    * @param secondaryStateEstimator  the secondary state estimator.
    */
   public void addSecondaryStateEstimator(String reinitializeVariableName, StateEstimatorController secondaryStateEstimator)
   {
      YoBoolean reinitialize = new YoBoolean(reinitializeVariableName, getEstimatorRegistry());
      BooleanSupplier reinitilizeSupplier = () ->
      {
         boolean ret = reinitialize.getValue();
         reinitialize.set(false);
         return ret;
      };
      addSecondaryStateEstimators(reinitilizeSupplier, secondaryStateEstimator);
   }

   /**
    * Optional: adds a secondary state estimator to run in parallel to the main state estimator.
    *
    * @param reinitilizeSupplier     function check at every tick to determine whether the secondary
    *                                state estimator should be reinitilized. See
    *                                {@link AvatarEstimatorThread#run()}.
    * @param secondaryStateEstimator the secondary state estimator.
    */
   public void addSecondaryStateEstimators(BooleanSupplier reinitilizeSupplier, StateEstimatorController secondaryStateEstimator)
   {
      if (!useStateEstimator())
         throw new IllegalOperationException("Cannot add state estimator because SensorReaderFactory.useStateEstimator() is false.");
      getSecondaryStateEstimators().add(reinitilizeSupplier, secondaryStateEstimator);
   }

   public void setYoGraphicsListRegistry(YoGraphicsListRegistry yoGraphicsListRegistry)
   {
      yoGraphicsListRegistryField.set(yoGraphicsListRegistry);
   }

   public AvatarEstimatorThread createAvatarEstimatorThread()
   {
      if (jointDesiredOutputWriterField.hasValue())
      {
         jointDesiredOutputWriterField.get().setJointDesiredOutputList(getDesiredJointDataHolder());
         getEstimatorRegistry().addChild(jointDesiredOutputWriterField.get().getYoVariableRegistry());
      }
      if (secondaryStateEstimatorFactoriesField.hasValue())
      {
         for (StateEstimatorControllerFactory stateEstimatorControllerFactory : secondaryStateEstimatorFactoriesField.get())
         {
            // Same gravity the main estimator gets, so a secondary estimator never needs its own copy.
            addSecondaryStateEstimator(stateEstimatorControllerFactory.createStateEstimator(getEstimatorFullRobotModel(), getSensorReader(), getGravity()));
         }
      }

      AvatarEstimatorThread avatarEstimatorThread = new AvatarEstimatorThread(getSensorReader(),
                                                                              getEstimatorFullRobotModel(),
                                                                              getHumanoidRobotContextData(),
                                                                              getMainStateEstimator(),
                                                                              getSecondaryStateEstimators(),
                                                                              createControllerCrashPublisher(),
                                                                              getEstimatorRegistry());

      avatarEstimatorThread.addRobotController(new RobotJointLimitWatcher(getEstimatorFullRobotModel().getOneDoFJoints(), getRawSensorOutputMap()));
      RobotConfigurationDataPublisher robotConfigurationDataPublisher = getRobotConfigurationDataPublisher();
      if (robotConfigurationDataPublisher != null)
      {
         avatarEstimatorThread.setRawOutputWriter(robotConfigurationDataPublisher);
      }
      ParameterLoaderHelper.loadParameters(this, getControllerParameters(), getEstimatorRegistry());

      FactoryTools.disposeFactory(this);
      return avatarEstimatorThread;
   }

   public StateEstimatorController createDRCKinematicsStateEstimator()
   {
      if (!useStateEstimator())
         return null;

      // Create DRC Estimator:
      KinematicsBasedStateEstimatorFactory estimatorFactory = new KinematicsBasedStateEstimatorFactory();
      estimatorFactory.setEstimatorFullRobotModel(getEstimatorFullRobotModel());
      estimatorFactory.setSensorInformation(getSensorInformation());
      estimatorFactory.setSensorOutputMapReadOnly(getProcessedSensorOutputMap());
      estimatorFactory.setGravity(getGravity());
      estimatorFactory.setStateEstimatorParameters(getStateEstimatorParameters());
      estimatorFactory.setContactableBodiesFactory(getContactableBodiesFactory());
      estimatorFactory.setEstimatorForceSensorDataHolder(getForceSensorDataHolder());
      estimatorFactory.setEstimatorCenterOfMassDataHolderToUpdate(getCenterOfMassDataHolder());
      estimatorFactory.setCenterOfPressureDataHolderFromController(getCenterOfPressureDataHolderFromController());
      estimatorFactory.setRobotMotionStatusFromController(getRobotMotionStatusFromController());
      estimatorFactory.setExternalPelvisCorrectorSubscriber(getExternalPelvisPoseSubscriberField());
      DRCKinematicsBasedStateEstimator stateEstimator = estimatorFactory.createStateEstimator(getEstimatorRegistry(),
                                                                                              getStateEstimatorParameters()::getEstimatorDT);

      if (asyncROS2NodeField.hasValue())
      {
         ForceSensorStateUpdater forceSensorStateUpdater = stateEstimator.getForceSensorStateUpdater();
         asyncROS2NodeField.get().createSubscription(inputTopicField.get().withTypeName(RequestWristForceSensorCalibrationPacket.class),
                                     subscriber -> forceSensorStateUpdater.requestWristForceSensorCalibrationAtomic());
         asyncROS2NodeField.get().createSubscriptionSampler(inputTopicField.get().withTypeName(ReinitializeStateEstimatorMessage.class),
                                                            sample ->
                                                            {
                                                               if (!sample.getRequestReinitialize())
                                                                  return;
                                                               if (sample.getReinitializeToWorldOrigin())
                                                                  stateEstimator.requestReinitializeEstimatorToWorldOrigin();
                                                               else
                                                                  stateEstimator.requestReinitializeEstimator();
                                                            });
      }

      return stateEstimator;
   }

   /**
    * With the invariant main estimator, also build the DRC estimator and run both: the InEKF is published while its
    * health check passes, the DRC estimator after it trips (or on request); the return is manual. Costs the DRC
    * estimator's time on top (about 0.15 ms per tick on Alex).
    */
   public void setInvariantFallbackToDRC(boolean invariantFallbackToDRC)
   {
      this.invariantFallbackToDRC = invariantFallbackToDRC;
   }

   /** Selects the invariant InEKF as the main estimator (built by {@link #createInvariantStateEstimator()}). */
   public void setUseInvariantStateEstimator(boolean useInvariantStateEstimator)
   {
      this.useInvariantStateEstimator = useInvariantStateEstimator;
   }

   /**
    * Configures every joint-level KF pre-filter this factory builds, before the estimator starts -- the hook
    * through which a robot installs, e.g., the redundancy-observed pair-noise law
    * ({@code JointLevelKFPreFilter.setOffAxisNoiseProvider}). Null (default) leaves the filters as built.
    */
   public void setJointLevelKFConfigurator(java.util.function.Consumer<us.ihmc.stateEstimation.jointLevel.JointLevelKFPreFilter> configurator)
   {
      this.jointLevelKFConfigurator = configurator;
   }

   /**
    * Makes the invariant main estimator estimate its accelerometer bias once, from the first
    * {@code windowSeconds} of standing still after start-up, and hold it
    * ({@link us.ihmc.stateEstimation.invariantEstimator.StaticAccelerometerBiasEstimator}). Without it the
    * invariant filter uses the joint-level provider's accelerometer bias, which the joint-level KF publishes as
    * zero. NaN or a non-positive value disables it (default).
    */
   public void setInvariantStaticAccelerometerBiasWindow(double windowSeconds)
   {
      this.invariantStaticAccelerometerBiasWindow = windowSeconds;
   }

   /**
    * Where the invariant main estimator's gyro bias comes from
    * ({@link us.ihmc.stateEstimation.invariantEstimator.InvariantGyroBiasSource}); default PROVIDER.
    */
   public void setInvariantGyroBiasSource(us.ihmc.stateEstimation.invariantEstimator.InvariantGyroBiasSource invariantGyroBiasSource)
   {
      this.invariantGyroBiasSource = invariantGyroBiasSource;
   }

   /** Enables/disables foot-referenced yaw seeding on the invariant main estimator (default true). */
   public void setInvariantEstimatorYawSeeding(boolean invariantEstimatorYawSeeding)
   {
      this.invariantEstimatorYawSeeding = invariantEstimatorYawSeeding;
   }

   /**
    * Creates the contact-aided right-invariant InEKF as a main {@link StateEstimatorController}: joints from
    * the processed sensor output (good-enough FK), InEKF floating base, optional yaw seeding, the root-joint
    * write, and CoM position/velocity published to the shared center-of-mass holder. Uses the same noise
    * defaults as {@code InvariantEKFStateEstimatorFactory}.
    */
   public StateEstimatorController createInvariantStateEstimator()
   {
      if (!useStateEstimator())
         return null;

      double estimatorDT = getStateEstimatorParameters().getEstimatorDT();
      String primaryImuName = getSensorInformation().getPrimaryBodyImu();
      FullHumanoidRobotModel fullRobotModel = getEstimatorFullRobotModel();

      // Joint-level pre-filter, built through the same dispatch factory as the DRC estimator: IMU
      // list filtered the same way, feet as rigid bodies, gravity as handed to the DRC factory. Its
      // registry is attached to the main estimator's registry right after construction.
      List<IMUSensorReadOnly> imuProcessedOutputs = new ArrayList<>();
      Collection<String> imuSensorsToUse = Arrays.asList(getSensorInformation().getIMUSensorsToUseInStateEstimator());
      for (IMUSensorReadOnly imu : getProcessedSensorOutputMap().getIMUOutputs())
      {
         if (imuSensorsToUse.contains(imu.getSensorName()))
            imuProcessedOutputs.add(imu);
      }
      List<RigidBodyBasics> feet = List.of(fullRobotModel.getFoot(RobotSide.LEFT), fullRobotModel.getFoot(RobotSide.RIGHT));
      YoRegistry preFilterRegistry = new YoRegistry("ProprioceptivePreFilter");
      // Captured eagerly: factory fields are disposed after construction, so the provider must hold
      // the VALUE, not a deferred call to getStateEstimatorParameters() (FactoryDisposedException).
      boolean cancelGravityFromAccelerationMeasurement = getStateEstimatorParameters().cancelGravityFromAccelerationMeasurement();
      ProprioceptivePreFilter preFilter = ProprioceptivePreFilterFactory.create(getProcessedSensorOutputMap(),
                                                                                getStateEstimatorParameters(),
                                                                                imuProcessedOutputs,
                                                                                feet,
                                                                                fullRobotModel.getElevator(), // enables the JOINT_KF mass-matrix process noise
                                                                                getGravity(),
                                                                                () -> cancelGravityFromAccelerationMeasurement,
                                                                                estimatorDT,
                                                                                preFilterRegistry);

      // 2026-07-16 (12 Hz investigation): when either the JointKF or the AlphaComplementary filter is
      // selected, ALSO build the other one and wrap both in a live-switchable source
      // (jointLevelSourceSelection YoEnum), so the live-switch A/B is available regardless of which
      // was configured at boot -- previously this only wrapped when JOINT_KF was the initial choice,
      // so booting into ALPHA_COMPLEMENTARY had no way to switch to JOINT_KF at runtime, an asymmetry
      // with no equivalent restriction the other way. Same InEKF base, joint q/qd source swappable
      // mid-session; biases stay pinned to whichever source was selected HERE at boot (see the wrapper's
      // class javadoc) so the switch is bumpless for the base state -- which is also what makes
      // ALPHA_COMPLEMENTARY a complete old-pipeline baseline (q, qd AND bias), not a hybrid running on
      // the JointKF's bias. NONE (raw sensor passthrough) has no counterpart to switch to and is left
      // unwrapped.
      if (preFilter instanceof us.ihmc.stateEstimation.jointLevel.JointLevelKFPreFilter jointKF)
      {
         if (jointLevelKFConfigurator != null)
            jointLevelKFConfigurator.accept(jointKF);
         ProprioceptivePreFilter alpha = us.ihmc.stateEstimation.jointLevel.AlphaComplementaryPreFilter.createForKinematicsEstimator(getProcessedSensorOutputMap(),
                                                                                                                                     getStateEstimatorParameters(),
                                                                                                                                     imuProcessedOutputs,
                                                                                                                                     feet,
                                                                                                                                     getGravity(),
                                                                                                                                     () -> cancelGravityFromAccelerationMeasurement,
                                                                                                                                     estimatorDT,
                                                                                                                                     preFilterRegistry);
         preFilter = new us.ihmc.stateEstimation.jointLevel.SwitchableJointLevelSource(jointKF,
                                                                                       alpha,
                                                                                       us.ihmc.stateEstimation.jointLevel.SwitchableJointLevelSource.JointLevelSource.JOINT_KF,
                                                                                       preFilterRegistry);
      }
      else if (preFilter instanceof us.ihmc.stateEstimation.jointLevel.AlphaComplementaryPreFilter alpha)
      {
         ProprioceptivePreFilter jointKF = us.ihmc.stateEstimation.jointLevel.JointLevelKFPreFilter.createForKinematicsEstimator(getProcessedSensorOutputMap(),
                                                                                                                                 getStateEstimatorParameters(),
                                                                                                                                 imuProcessedOutputs,
                                                                                                                                 feet,
                                                                                                                                 fullRobotModel.getElevator(),
                                                                                                                                 getGravity(),
                                                                                                                                 () -> cancelGravityFromAccelerationMeasurement,
                                                                                                                                 estimatorDT,
                                                                                                                                 preFilterRegistry);
         if (jointLevelKFConfigurator != null)
            jointLevelKFConfigurator.accept((us.ihmc.stateEstimation.jointLevel.JointLevelKFPreFilter) jointKF);
         preFilter = new us.ihmc.stateEstimation.jointLevel.SwitchableJointLevelSource(jointKF,
                                                                                       alpha,
                                                                                       us.ihmc.stateEstimation.jointLevel.SwitchableJointLevelSource.JointLevelSource.ALPHA_COMPLEMENTARY,
                                                                                       preFilterRegistry);
      }

      InvariantMainStateEstimator mainStateEstimator = new InvariantMainStateEstimator(fullRobotModel,
                                                                                       getProcessedSensorOutputMap(),
                                                                                       primaryImuName,
                                                                                       getCenterOfMassDataHolder(), // same holder published to the controller context
                                                                                       estimatorDT,
                                                                                       1.0e-4, // gyroVariance
                                                                                       1.0e-3, // accelVariance
                                                                                       1.0e-6, // contactVariance
                                                                                       1.0e-4, // contactMeasurementVariance
                                                                                       1.0,    // initialCovariance
                                                                                       getGravity(),
                                                                                       invariantEstimatorYawSeeding,
                                                                                       preFilter);
      mainStateEstimator.getYoRegistry().addChild(preFilterRegistry);

      mainStateEstimator.getInvariantEKFStateEstimator().setGyroBiasSource(invariantGyroBiasSource);
      if (invariantStaticAccelerometerBiasWindow > 0.0)
      {
         us.ihmc.stateEstimation.invariantEstimator.InvariantEKFStateEstimator invariantEKF = mainStateEstimator.getInvariantEKFStateEstimator();
         invariantEKF.setStaticAccelerometerBiasEstimator(new us.ihmc.stateEstimation.invariantEstimator.StaticAccelerometerBiasEstimator(
               getGravity(),
               invariantStaticAccelerometerBiasWindow,
               us.ihmc.stateEstimation.invariantEstimator.StaticAccelerometerBiasEstimator.DEFAULT_STILL_GYRO_NORM,
               invariantEKF.getYoRegistry()));
      }

      switch (invariantContactSource)
      {
         case FOOT_SWITCHES:
            mainStateEstimator.getInvariantEKFStateEstimator().setContactProbabilityProvider(createInvariantFootSwitchProvider(mainStateEstimator));
            break;
         case KINEMATIC_DETECTOR:
            // Leave the estimator's built-in KinematicContactDetector (installed in its constructor).
            break;
      }

      return mainStateEstimator;
   }

   /**
    * Builds the robot's production foot switches (same factory, feet, and thresholds as the DRC
    * estimator path in {@link KinematicsBasedStateEstimatorFactory}) on the estimator robot model and
    * wraps them as the invariant estimator's {@link FootSwitchContactProbabilityProvider}. The
    * contactable feet are built on the invariant estimator's own reference frames, which it refreshes
    * each tick before polling the provider.
    * <p>
    * Joint-torque switches are configured by {@link #configureInvariantFootSwitches}: their velocity gate
    * would read the root twist this filter writes, so they detect contact from inertia-compensated force
    * instead. The gate and the feet's relative velocity check stay parameters
    * ({@code <foot>InvariantEstimatorUseVelocityGate}, {@code ...UseRelativeVelocityCheck}), switchable at run time.
    */
   private FootSwitchContactProbabilityProvider createInvariantFootSwitchProvider(InvariantMainStateEstimator mainStateEstimator)
   {
      FullHumanoidRobotModel fullRobotModel = getEstimatorFullRobotModel();
      InvariantEKFStateEstimator invariantEstimator = mainStateEstimator.getInvariantEKFStateEstimator();
      // With the DRC fallback both estimators build the same foot switches; the InEKF's then go in their own registry.
      // Without it they stay where they always were (log tools address them as name@DRCEstimatorThread).
      YoRegistry footSwitchRegistry = getEstimatorRegistry();
      if (invariantFallbackToDRC)
      {
         footSwitchRegistry = new YoRegistry("InvariantFootSwitches");
         getEstimatorRegistry().addChild(footSwitchRegistry);
      }

      ContactableBodiesFactory<RobotSide> contactableBodiesFactory = newContactableBodiesFactory();
      contactableBodiesFactory.setFullRobotModel(fullRobotModel);
      contactableBodiesFactory.setReferenceFrames(invariantEstimator.getReferenceFrames());
      SideDependentList<ContactableFoot> bipedFeet = new SideDependentList<>(contactableBodiesFactory.createFootContactableFeet());

      double totalRobotWeight = MultiBodySystemMissingTools.computeSubTreeMass(fullRobotModel.getElevator()) * Math.abs(getGravity());
      SideDependentList<FootSwitchFactory> footSwitchFactories = getStateEstimatorParameters().getFootSwitchFactories();
      configureInvariantFootSwitches(footSwitchFactories);
      SideDependentList<String> feetForceSensorNames = getSensorInformation().getFeetForceSensorNames();

      SideDependentList<FootSwitchInterface> footSwitches = new SideDependentList<>();
      for (RobotSide robotSide : RobotSide.values)
      {
         String namePrefix = bipedFeet.get(robotSide).getName() + "InvariantEstimator";
         String footForceSensorName = feetForceSensorNames == null ? null : feetForceSensorNames.get(robotSide);
         ForceSensorDataReadOnly footForceSensor = footForceSensorName == null ? null : getForceSensorDataHolder().getData(footForceSensorName);

         FootSwitchInterface footSwitch = footSwitchFactories.get(robotSide)
                                                             .newFootSwitch(namePrefix,
                                                                            bipedFeet.get(robotSide),
                                                                            Collections.singleton(bipedFeet.get(robotSide.getOppositeSide())),
                                                                            fullRobotModel.getRootBody(),
                                                                            footForceSensor,
                                                                            totalRobotWeight,
                                                                            getStateEstimatorParameters()::getEstimatorDT,
                                                                            footSwitchRegistry);
         footSwitches.put(robotSide, footSwitch);
      }
      pairInvariantFootSwitches(footSwitches);
      // The same switches give the kinematic velocity measurement its center of pressure (when enabled).
      SideDependentList<java.util.List<? extends us.ihmc.euclid.referenceFrame.interfaces.FramePoint2DReadOnly>> contactPoints = new SideDependentList<>();
      for (RobotSide robotSide : RobotSide.values)
         contactPoints.put(robotSide, bipedFeet.get(robotSide).getContactPoints2D());
      invariantEstimator.setCenterOfPressureSources(footSwitches, contactPoints);

      return new FootSwitchContactProbabilityProvider(footSwitches, getStateEstimatorParameters().getEstimatorDT(), footSwitchRegistry);
   }

   /**
    * Invariant-filter contact detection that does not read the filter's own linear velocity (see
    * {@link us.ihmc.commonWalkingControlModules.sensors.footSwitch.JointTorqueBasedFootSwitch}). Call on the
    * factories BEFORE building the switches: the parameters take their defaults at construction. Other
    * factory types are left as they are. Shared with the log replay so both build the same detector.
    */
   public static void configureInvariantFootSwitches(SideDependentList<FootSwitchFactory> footSwitchFactories)
   {
      for (RobotSide robotSide : RobotSide.values)
      {
         if (footSwitchFactories.get(robotSide) instanceof us.ihmc.commonWalkingControlModules.sensors.footSwitch.JointTorqueBasedFootSwitchFactory factory)
            factory.useEstimatorIndependentDetection();
      }
   }

   /** Pairs the two joint-torque switches for the relative velocity check, whatever factory instances built them. */
   public static void pairInvariantFootSwitches(SideDependentList<? extends FootSwitchInterface> footSwitches)
   {
      if (footSwitches.get(RobotSide.LEFT) instanceof us.ihmc.commonWalkingControlModules.sensors.footSwitch.JointTorqueBasedFootSwitch left
          && footSwitches.get(RobotSide.RIGHT) instanceof us.ihmc.commonWalkingControlModules.sensors.footSwitch.JointTorqueBasedFootSwitch right)
      {
         left.setOtherFootSwitch(right);
         right.setOtherFootSwitch(left);
      }
   }

   /**
    * Selects the contact-probability source for the invariant main estimator (foot switches by default,
    * built-in kinematic detector otherwise). See {@link #invariantContactSource}. Set the same value on the
    * sim and hardware avatar factories to run an identical contact source in both.
    */
   public void setInvariantContactSource(InvariantContactSource invariantContactSource)
   {
      this.invariantContactSource = invariantContactSource;
   }

   public StateEstimatorController createEKFStateEstimator()
   {
      if (!useStateEstimator())
         return null;

      double estimatorDT = getStateEstimatorParameters().getEstimatorDT();
      HumanoidRobotSensorInformation sensorInformation = getSensorInformation();
      SideDependentList<String> footForceSensorNames = sensorInformation.getFeetForceSensorNames();
      String primaryImuName = sensorInformation.getPrimaryBodyImu();
      Collection<String> imuSensorNames = Arrays.asList(sensorInformation.getIMUSensorsToUseInStateEstimator());
      HumanoidRobotEKFWithSimpleJoints ekfStateEstimator = new HumanoidRobotEKFWithSimpleJoints(getEstimatorFullRobotModel(),
                                                                                                primaryImuName,
                                                                                                imuSensorNames,
                                                                                                footForceSensorNames,
                                                                                                getRawSensorOutputMap(),
                                                                                                estimatorDT,
                                                                                                getGravity(),
                                                                                                getProcessedSensorOutputMap(),
                                                                                                getEstimatorFullRobotModel());

      InputStream ekfParameterStream = LeggedRobotEKF.class.getResourceAsStream("/ekf.xml");
      if (ekfParameterStream == null)
      {
         throw new RuntimeException("Did not find parameter file for EKF.");
      }
      ParameterLoaderHelper.loadParameters(this, ekfParameterStream, ekfStateEstimator.getYoRegistry());
      return ekfStateEstimator;
   }

   public AsyncROS2Node getAsyncROS2Node()
   {
      if (asyncROS2NodeField.hasValue())
         return asyncROS2NodeField.get();
      else
         return null;
   }

   public ROS2Topic<?> getOutputTopic()
   {
      if (outputTopicField.hasValue())
         return outputTopicField.get();
      else
         return null;
   }

   public ROS2Topic<?> getInputTopic()
   {
      if (inputTopicField.hasValue())
         return inputTopicField.get();
      else
         return null;
   }

   private ROS2Publisher<ControllerCrashNotificationPacket> createControllerCrashPublisher()
   {
      if (asyncROS2NodeField.hasValue())
         return asyncROS2NodeField.get().createPublisher(ControllerAPI.getTopic(outputTopicField.get(), ControllerCrashNotificationPacket.class));
      else
         return null;
   }

   public Double getGravity()
   {
      return gravityField.get();
   }

   /**
    * Sets the magnitude of gravity to use in the state estimator, the sign of the value is not
    * considered.
    *
    * @param gravity magnitude of the gravitational acceleration.
    */
   public void setGravity(double gravity)
   {
      gravityField.set(gravity);
   }

   public HumanoidRobotContextDataFactory getHumanoidRobotContextDataFactory()
   {
      return humanoidRobotContextDataFactoryField.get();
   }

   /**
    * The factory to create the context for the state estimator needed to run with the
    * {@link BarrierScheduler}.
    *
    * @param contextDataFactory the context factory.
    */
   public void setHumanoidRobotContextDataFactory(HumanoidRobotContextDataFactory contextDataFactory)
   {
      humanoidRobotContextDataFactoryField.set(contextDataFactory);
   }

   public HumanoidRobotContextJointData getHumanoidRobotContextJointData()
   {
      if (!humanoidRobotContextJointDataField.hasValue())
         humanoidRobotContextJointDataField.set(new HumanoidRobotContextJointData(getOneDoFJoints().length));
      return humanoidRobotContextJointDataField.get();
   }

   public SensorDataContext getSensorDataContext()
   {
      if (!sensorDataContextField.hasValue())
         sensorDataContextField.set(new SensorDataContext(getEstimatorFullRobotModel()));
      return sensorDataContextField.get();
   }

   public HumanoidRobotContextData getHumanoidRobotContextData()
   {
      if (!humanoidRobotContextDataField.hasValue())
      {
         HumanoidRobotContextDataFactory contextDataFactory = getHumanoidRobotContextDataFactory();
         contextDataFactory.setForceSensorDataHolder(getForceSensorDataHolder());
         contextDataFactory.setCenterOfMassDataHolder(getCenterOfMassDataHolder());
         contextDataFactory.setCenterOfPressureDataHolder(getCenterOfPressureDataHolderFromController());
         contextDataFactory.setRobotMotionStatusHolder(getRobotMotionStatusFromController());
         contextDataFactory.setJointDesiredOutputList(getDesiredJointDataHolder());
         contextDataFactory.setProcessedJointData(getHumanoidRobotContextJointData());
         contextDataFactory.setSensorDataContext(getSensorDataContext());
         humanoidRobotContextDataField.set(contextDataFactory.createHumanoidRobotContextData());
      }
      return humanoidRobotContextDataField.get();
   }

   public LowLevelOneDoFJointDesiredDataHolder getDesiredJointDataHolder()
   {
      if (!desiredJointDataHolderField.hasValue())
         desiredJointDataHolderField.set(new LowLevelOneDoFJointDesiredDataHolder(getControllableOneDoFJoints()));
      return desiredJointDataHolderField.get();
   }

   public RobotMotionStatusHolder getRobotMotionStatusFromController()
   {
      if (!robotMotionStatusFromControllerField.hasValue())
         robotMotionStatusFromControllerField.set(new RobotMotionStatusHolder());
      return robotMotionStatusFromControllerField.get();
   }

   public CenterOfPressureDataHolder getCenterOfPressureDataHolderFromController()
   {
      if (!centerOfPressureDataHolderFromControllerField.hasValue())
         centerOfPressureDataHolderFromControllerField.set(new CenterOfPressureDataHolder(getEstimatorFullRobotModel()));
      return centerOfPressureDataHolderFromControllerField.get();
   }

   public ForceSensorDataHolder getForceSensorDataHolder()
   {
      if (!forceSensorDataHolderField.hasValue())
         forceSensorDataHolderField.set(new ForceSensorDataHolder(getForceSensorDefinitions()));
      return forceSensorDataHolderField.get();
   }

   public CenterOfMassDataHolder getCenterOfMassDataHolder()
   {
      if (!centerOfMassDataHolderField.hasValue())
         centerOfMassDataHolderField.set(new CenterOfMassDataHolder());
      return centerOfMassDataHolderField.get();
   }

   public ForceSensorDefinition[] getForceSensorDefinitions()
   {
      if (!forceSensorDefinitionsField.hasValue())
         forceSensorDefinitionsField.set(getEstimatorFullRobotModel().getForceSensorDefinitions());
      return forceSensorDefinitionsField.get();
   }

   public IMUDefinition[] getIMUDefinitions()
   {
      if (!imuDefinitionsField.hasValue())
         imuDefinitionsField.set(getEstimatorFullRobotModel().getIMUDefinitions());
      return imuDefinitionsField.get();
   }

   public SensorReaderFactory getSensorReaderFactory()
   {
      return sensorReaderFactoryField.get();
   }

   /**
    * Sets the factory used to create the sensor reader.
    *
    * @param sensorReaderFactory the sensor reader factory.
    */
   public void setSensorReaderFactory(SensorReaderFactory sensorReaderFactory)
   {
      sensorReaderFactoryField.set(sensorReaderFactory);
   }

   public boolean useStateEstimator()
   {
      return getSensorReaderFactory().useStateEstimator();
   }

   public SensorReader getSensorReader()
   {
      if (!sensorReaderField.hasValue())
      {
         // This is only used by the perfect sensor reader if we are not using the estimator. It will update the data structure.
         getSensorReaderFactory().setForceSensorDataHolder(getForceSensorDataHolder());
         getSensorReaderFactory().build(getRootJoint(), getIMUDefinitions(), getForceSensorDefinitions(), getDesiredJointDataHolder(), getEstimatorRegistry());
         sensorReaderField.set(getSensorReaderFactory().getSensorReader());
      }
      return sensorReaderField.get();
   }

   public SensorOutputMapReadOnly getRawSensorOutputMap()
   {
      if (!rawSensorOutputMapField.hasValue())
         rawSensorOutputMapField.set(getSensorReader().getRawSensorOutputMap());
      return rawSensorOutputMapField.get();
   }

   public SensorOutputMapReadOnly getProcessedSensorOutputMap()
   {
      if (!processedSensorOutputMapField.hasValue())
         processedSensorOutputMapField.set(getSensorReader().getProcessedSensorOutputMap());
      return processedSensorOutputMapField.get();
   }

   public FullHumanoidRobotModel getEstimatorFullRobotModel()
   {
      return estimatorFullRobotModelField.get();
   }

   /**
    * Sets the full-robot model that is to be used by the state estimator.
    *
    * @param estimatorFullRobotModel the full-robot model
    */
   public void setEstimatorFullRobotModel(FullHumanoidRobotModel estimatorFullRobotModel)
   {
      estimatorFullRobotModelField.set(estimatorFullRobotModel);
   }

   public FloatingJointBasics getRootJoint()
   {
      if (!rootJointField.hasValue())
         rootJointField.set(getEstimatorFullRobotModel().getRootJoint());
      return rootJointField.get();
   }

   public OneDoFJointBasics[] getOneDoFJoints()
   {
      if (!oneDoFJointsField.hasValue())
         oneDoFJointsField.set(getEstimatorFullRobotModel().getOneDoFJoints());
      return oneDoFJointsField.get();
   }

   public OneDoFJointBasics[] getControllableOneDoFJoints()
   {
      if (!controllableOneDoFJointsField.hasValue())
         controllableOneDoFJointsField.set(getEstimatorFullRobotModel().getControllableOneDoFJoints());
      return controllableOneDoFJointsField.get();
   }

   public ContactableBodiesFactory<RobotSide> getContactableBodiesFactory()
   {
      if (!contactableBodiesFactoryField.hasValue())
         contactableBodiesFactoryField.set(newContactableBodiesFactory());
      return contactableBodiesFactoryField.get();
   }

   /**
    * A fresh contactable-bodies factory from the contact-point parameters. These factories are single-use: the invariant
    * estimator's foot switches take their own, so that the DRC estimator (built alongside for the fallback) can still use
    * the shared one.
    */
   private ContactableBodiesFactory<RobotSide> newContactableBodiesFactory()
   {
      {
         RobotContactPointParameters<RobotSide> contactPointParameters = getContactPointParameters();
         List<String> additionalContactRigidBodyNames = contactPointParameters.getAdditionalContactRigidBodyNames();
         List<String> additionalContactNames = contactPointParameters.getAdditionalContactNames();
         List<RigidBodyTransform> additionalContactTransforms = contactPointParameters.getAdditionalContactTransforms();
         SegmentDependentList<RobotSide, ArrayList<Point2D>> footContactPoints = contactPointParameters.getFootContactPoints();
         SegmentDependentList<RobotSide, Point2D> toeContactPoints = contactPointParameters.getControllerToeContactPoints();
         SegmentDependentList<RobotSide, LineSegment2D> toeContactLines = contactPointParameters.getControllerToeContactLines();

         ContactableBodiesFactory<RobotSide> contactableBodiesFactory = new ContactableBodiesFactory<>();
         contactableBodiesFactory.setFootContactPoints(footContactPoints);
         contactableBodiesFactory.setToeContactParameters(toeContactPoints, toeContactLines);
         for (int i = 0; i < contactPointParameters.getAdditionalContactNames().size(); i++)
         {
            contactableBodiesFactory.addAdditionalContactPoint(additionalContactRigidBodyNames.get(i),
                                                               additionalContactNames.get(i),
                                                               additionalContactTransforms.get(i));
         }
         return contactableBodiesFactory;
      }
   }

   public RobotContactPointParameters<RobotSide> getContactPointParameters()
   {
      return contactPointParametersField.get();
   }

   /**
    * Sets the contact point parameters that is used by the state estimator for creating contactable
    * bodies.
    *
    * @param contactPointParameters the contact point parameters.
    */
   public void setContactPointParameters(RobotContactPointParameters<RobotSide> contactPointParameters)
   {
      contactPointParametersField.set(contactPointParameters);
   }

   public StateEstimatorParameters getStateEstimatorParameters()
   {
      return stateEstimatorParametersField.get();
   }

   public WholeBodyControllerParameters<RobotSide> getControllerParameters()
   {
      return controllerParametersField.get();
   }

   public HumanoidRobotSensorInformation getSensorInformation()
   {
      return sensorInformationField.get();
   }

   /**
    * Sets the sensor information that is to be used by the state estimator to retrieve sensors such as
    * wrist force/torque sensors.
    *
    * @param sensorInformation the sensor information.
    */
   public void setSensorInformation(HumanoidRobotSensorInformation sensorInformation)
   {
      sensorInformationField.set(sensorInformation);
   }

   public PelvisPoseCorrectionCommunicatorInterface getExternalPelvisPoseSubscriberField()
   {
      if (externalPelvisPoseSubscriberField.hasValue())
         return externalPelvisPoseSubscriberField.get();
      else
         return null;
   }

   public StateEstimatorController getMainStateEstimator()
   {
      if (!mainStateEstimatorField.hasValue())
      {
         if (useInvariantStateEstimator && invariantFallbackToDRC)
            mainStateEstimatorField.set(new us.ihmc.stateEstimation.invariantEstimator.InvariantWithFallbackStateEstimator(getEstimatorFullRobotModel(),
                                                                                                                          (InvariantMainStateEstimator) createInvariantStateEstimator(),
                                                                                                                          createDRCKinematicsStateEstimator(),
                                                                                                                          getCenterOfMassDataHolder()));
         else if (useInvariantStateEstimator)
            mainStateEstimatorField.set(createInvariantStateEstimator());
         else
            mainStateEstimatorField.set(createDRCKinematicsStateEstimator());
      }
      return mainStateEstimatorField.get();
   }

   /**
    * Optional: sets the main state estimator to use.
    * <p>
    * Two distinct state estimators can be built with this factory using:
    * <ul>
    * <li>{@link #createDRCKinematicsStateEstimator()} to create the default main state estimator.
    * <li>{@link #createEKFStateEstimator()} to create a state estimator that is based on an Extended
    * Kalman Filter.
    * </ul>
    * </p>
    *
    * @param mainStateEstimator the instance of the main state estimator.
    */
   public void setMainStateEstimator(StateEstimatorController mainStateEstimator)
   {
      if (mainStateEstimatorField.hasValue())
         throw new IllegalOperationException("The main state estimator has already been set.");
      mainStateEstimatorField.set(mainStateEstimator);
   }

   public PairList<BooleanSupplier, StateEstimatorController> getSecondaryStateEstimators()
   {
      if (!secondaryStateEstimatorsField.hasValue())
         secondaryStateEstimatorsField.set(new PairList<>());
      return secondaryStateEstimatorsField.get();
   }

   public List<StateEstimatorControllerFactory> getSecondaryStateEstimatorFactories()
   {
      if (!secondaryStateEstimatorFactoriesField.hasValue())
         secondaryStateEstimatorFactoriesField.set(new ArrayList<>());
      return secondaryStateEstimatorFactoriesField.get();
   }

   public RobotConfigurationDataPublisher getRobotConfigurationDataPublisher()
   {
      if (!asyncROS2NodeField.hasValue())
         return null;

      if (!robotConfigurationDataPublisherField.hasValue())
      {
         ForceSensorDataHolderReadOnly forceSensorDataHolderToSend = getForceSensorDataHolder();
         if (getMainStateEstimator() != null && getMainStateEstimator().getForceSensorOutputWithGravityCancelled() != null)
            forceSensorDataHolderToSend = getMainStateEstimator().getForceSensorOutputWithGravityCancelled();

         RobotConfigurationDataPublisherFactory factory = new RobotConfigurationDataPublisherFactory();
         factory.setDefinitionsToPublish(getEstimatorFullRobotModel());
         factory.setSensorSource(getEstimatorFullRobotModel(), forceSensorDataHolderToSend, getRawSensorOutputMap());
         factory.setRobotMotionStatusHolder(getRobotMotionStatusFromController());
         factory.setROS2Info(asyncROS2NodeField.get(), outputTopicField.get());
         factory.setPublishPeriod(Conversions.secondsToNanoseconds(StateEstimatorParameters.ROBOT_CONFIGURATION_DATA_PUBLISH_DT));
         robotConfigurationDataPublisherField.set(factory.createRobotConfigurationDataPublisher());
      }
      return robotConfigurationDataPublisherField.get();
   }

   /**
    * Optional: sets a custom publisher for {@link RobotConfigurationData}.
    *
    * @param publisher the custom publisher.
    */
   public void setRobotConfigurationDataPublisher(RobotConfigurationDataPublisher publisher)
   {
      if (publisher != null)
         robotConfigurationDataPublisherField.set(publisher);
   }

   public YoRegistry getEstimatorRegistry()
   {
      return estimatorRegistry;
   }
}
