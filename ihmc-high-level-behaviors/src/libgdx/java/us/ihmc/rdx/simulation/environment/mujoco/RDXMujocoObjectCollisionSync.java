package us.ihmc.rdx.simulation.environment.mujoco;

import org.bytedeco.javacpp.BytePointer;
import org.bytedeco.javacpp.DoublePointer;
import us.ihmc.avatar.scs2.SCS2AvatarSimulation;
import us.ihmc.euclid.orientation.interfaces.Orientation3DReadOnly;
import us.ihmc.euclid.shape.primitives.Box3D;
import us.ihmc.euclid.shape.primitives.Sphere3D;
import us.ihmc.euclid.shape.primitives.interfaces.Shape3DBasics;
import us.ihmc.euclid.transform.RigidBodyTransform;
import us.ihmc.euclid.tuple4D.Quaternion;
import us.ihmc.log.LogTools;
import us.ihmc.rdx.simulation.environment.RDXEnvironmentBuilder;
import us.ihmc.rdx.simulation.environment.object.RDXEnvironmentObject;
import us.ihmc.rdx.simulation.environment.object.RDXInteractableObjectLibrary;
import us.ihmc.rdx.simulation.environment.object.objects.terrain.RDXProceduralGroundObject;
import us.ihmc.rdx.simulation.environment.object.objects.terrain.RDXProceduralTerrainObject;
import us.ihmc.euclid.tuple3D.Point3D;
import us.ihmc.simulationConstructionSetTools.util.environments.procedural.ProceduralTerrainGeometry.TerrainBox;
import us.ihmc.scs2.definition.controller.interfaces.Controller;
import us.ihmc.scs2.simulation.mujoco.Mujoco;
import us.ihmc.scs2.simulation.mujoco.Mujoco.mjData;
import us.ihmc.scs2.simulation.mujoco.Mujoco.mjModel;
import us.ihmc.scs2.simulation.mujoco.physicsEngine.MujocoMultiBodyDynamicsWorld;
import us.ihmc.scs2.simulation.mujoco.physicsEngine.MujocoMultiBodyRobot;
import us.ihmc.scs2.simulation.mujoco.physicsEngine.MujocoMultiBodyRobotFactory;
import us.ihmc.scs2.simulation.mujoco.physicsEngine.MujocoPhysicsEngine;
import us.ihmc.scs2.simulation.mujoco.physicsEngine.MujocoRobot;
import us.ihmc.scs2.simulation.physicsEngine.PhysicsEngine;
import us.ihmc.scs2.simulation.robot.Robot;
import us.ihmc.scs2.simulation.robot.multiBodySystem.interfaces.SimJointBasics;
import us.ihmc.scs2.simulation.robot.multiBodySystem.interfaces.SimRigidBodyBasics;
import us.ihmc.yoVariables.registry.YoRegistry;

import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.StandardCopyOption;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.IdentityHashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ConcurrentHashMap;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Copies RDX environment-builder collisions into the running MuJoCo model.
 * <p>
 * When a visual GLB has {@code <stem>_collision.stl} beside it, that file is the collision mesh.
 * Objects without one keep their box or sphere. Only classes registered in
 * {@link RDXInteractableObjectLibrary} are free bodies. Everything else is mocap, so contact
 * cannot move it and it adds no degrees of freedom. Dragging a free object writes its joint
 * pose while it is selected. An {@link RDXMujocoArticulatedObject}, such as the articulated door
 * or an object built from a URDF, is its own jointed mechanism with a welded root. Adding or
 * removing an object rebuilds the world XML and recompiles, keeping the robot state.
 */
public class RDXMujocoObjectCollisionSync implements Controller
{
   private static final double CHANGE_EPSILON = 1.0e-5;
   private static final String WORLD_BODY_END = "</worldbody>";
   /** Factory geom names are {@code terrain_<terrainIndex>_<shapeIndex>}. */
   private static final Pattern FACTORY_TERRAIN_GEOM = Pattern.compile("name=\"terrain_(\\d+)_(\\d+)\"");

   private final RDXMujocoEnvironment environment;
   private final int groundCollisionShapeCount;
   private final YoRegistry registry = new YoRegistry(getClass().getSimpleName());
   private final Set<String> warnedUnsupportedTypes = new HashSet<>();
   private final Set<String> warnedMissingHulls = new HashSet<>();
   private final Quaternion quaternion = new Quaternion();

   private final AtomicReference<List<RDXMujocoArticulatedDynamics>> articulatedCommands = new AtomicReference<>(List.of());
   /** Joint positions of each articulated object, written by physics and applied on the UI thread. */
   private final Map<String, double[]> simulatedArticulatedJoints = new ConcurrentHashMap<>();
   /** World pose of each dynamic object's collision body, written by physics and applied on the UI thread. */
   private final Map<String, double[]> simulatedObjectPoses = new ConcurrentHashMap<>();
   /** What each articulated object bound against the compiled model. Cleared on every recompile. */
   private final Map<String, Object> articulatedBindings = new HashMap<>();
   /**
    * Where each free object was put, by loading it or by the user dragging it, so {@link #resetEnvironment} can put it back
    * after physics moved it. UI thread only.
    */
   private final Map<RDXEnvironmentObject, RigidBodyTransform> homePoses = new IdentityHashMap<>();
   /** Counts environment resets: requested on the UI thread, published with the snapshot that holds them, then applied by physics. */
   private final AtomicInteger requestedReset = new AtomicInteger();
   private volatile int publishedReset;
   private volatile int appliedReset;

   private MujocoPhysicsEngine physicsEngine;
   private Robot robot;
   private RDXMujocoFingerJointCollisions fingerJointCollisions = RDXMujocoFingerJointCollisions.none();
   private String baseWorldXml;
   private File worldXmlFile;
   private String compiledStructureKey = "";
   private int missingGeomRetries;
   private boolean physicsSyncBroken;
   private int preservedNq = -1;
   private int preservedNv = -1;

   public RDXMujocoObjectCollisionSync(RDXMujocoEnvironment environment)
   {
      this.environment = environment;
      this.groundCollisionShapeCount = environment.getGroundCollisionShapeCount();
   }

   public void attach(SCS2AvatarSimulation simulation)
   {
      PhysicsEngine engine = simulation.getSimulationConstructionSet().getPhysicsEngine();
      if (!(engine instanceof MujocoPhysicsEngine mujocoPhysicsEngine))
      {
         LogTools.error("RDX object collisions were not attached: the simulation is not running MuJoCo");
         return;
      }
      physicsEngine = mujocoPhysicsEngine;
      robot = simulation.getRobot();
      fingerJointCollisions = RDXMujocoFingerJointCollisions.fromRobot(robot);
      simulation.getRobot().getControllerManager().addController(this);
   }

   /**
    * Read the builder on the UI thread and publish the collision list the physics thread and the
    * collision visualizer both consume.
    */
   public void syncFrom(RDXEnvironmentBuilder environmentBuilder)
   {
      // Until physics has applied a reset, what it reports is from before the reset, so do not copy it back
      int reset = requestedReset.get();
      boolean resetPending = reset != appliedReset;
      List<RDXMujocoCollisionShape> shapes = new ArrayList<>();
      List<RDXMujocoArticulatedDynamics> articulated = new ArrayList<>();
      homePoses.keySet().retainAll(new HashSet<>(environmentBuilder.getAllObjects()));
      for (RDXEnvironmentObject object : environmentBuilder.getAllObjects())
      {
         if (object instanceof RDXMujocoArticulatedObject articulatedObject)
         {
            double[] jointPositions = simulatedArticulatedJoints.get(baseName(object));
            if (jointPositions != null && !resetPending)
               articulatedObject.applySimulatedJointPositions(jointPositions);
            articulated.add(articulatedObject.captureDynamics());
            continue;
         }
         if (!resetPending)
            applySimulatedObjectPose(object);
         rememberHomePose(object);
         RDXMujocoCollisionShape shape = toCollisionShape(object);
         if (shape != null)
            shapes.add(shape);
      }
      articulatedCommands.set(List.copyOf(articulated));
      // Adding or removing the ground changes the shapes, which triggers the recompile that reads this
      environment.setReplaceFlatGround(environmentBuilder.getAllObjects().stream().anyMatch(RDXProceduralGroundObject.class::isInstance));

      List<RDXMujocoCollisionShape> current = environment.getObjectCollisions();
      if (!same(current, shapes))
         environment.setObjectCollisions(shapes);
      // The snapshot just published holds the reset poses and joint positions, so physics can apply it now
      publishedReset = reset;
   }

   /**
    * Puts the environment back the way it was placed: each free object where it was loaded or last dragged to, and each
    * articulated object's joints where they start, such as a door closed. Edits to the environment are kept; only what
    * physics moved goes back. Call on the UI thread, such as when the simulation is reset.
    */
   public void resetEnvironment(RDXEnvironmentBuilder environmentBuilder)
   {
      for (RDXEnvironmentObject object : environmentBuilder.getAllObjects())
      {
         if (object instanceof RDXMujocoArticulatedObject articulatedObject)
         {
            articulatedObject.resetJointPositions();
            continue;
         }
         RigidBodyTransform homePose = homePoses.get(object);
         if (homePose != null && !object.getIsSelected())
            object.setTransformToWorld(homePose);
      }
      simulatedObjectPoses.clear();
      simulatedArticulatedJoints.clear();
      if (physicsEngine != null && !physicsSyncBroken)
         requestedReset.incrementAndGet();
      syncFrom(environmentBuilder);
   }

   /** A free object's pose counts as placed when it first shows up and while the user drags it, not when physics moves it. */
   private void rememberHomePose(RDXEnvironmentObject object)
   {
      if (!RDXInteractableObjectLibrary.isInteractable(object))
         return;
      RigidBodyTransform homePose = homePoses.get(object);
      if (homePose == null)
         homePoses.put(object, new RigidBodyTransform(object.getObjectTransform()));
      else if (object.getIsSelected())
         homePose.set(object.getObjectTransform());
   }

   @Override
   public void doControl()
   {
      if (physicsEngine == null || physicsSyncBroken)
         return;

      List<RDXMujocoCollisionShape> shapes = environment.getObjectCollisions();
      List<RDXMujocoArticulatedDynamics> articulated = articulatedCommands.get();
      String structureKey = structureKey(shapes, articulated);
      if (!fingerJointCollisions.isEmpty())
         structureKey = structureKey + "hands\n";
      MujocoMultiBodyDynamicsWorld world = physicsEngine.getDynamicsWorld();
      mjModel model = world.getModel();
      if (model == null || model.isNull())
         return;

      int reset = publishedReset;
      boolean applyReset = reset != appliedReset;
      if (!structureKey.equals(compiledStructureKey))
         recompile(world, shapes, articulated, structureKey);
      else
      {
         writePoses(model, world.getData(), shapes);
         fingerJointCollisions.writeConfiguration(robot, model, world.getData());
         syncArticulated(model, world.getData(), articulated, applyReset);
      }

      if (applyReset && !physicsSyncBroken)
      {
         // Recompiling may have replaced the model, so look it up again
         mjModel resetModel = world.getModel();
         mjData resetData = world.getData();
         writeAllFreeJoints(resetModel, resetData, shapes);
         syncArticulated(resetModel, resetData, articulated, true);
         Mujoco.mj_forward(resetModel, resetData);
         appliedReset = reset;
      }
   }

   /** Every free object to the pose in its snapshot, at rest, as on a reset. */
   private void writeAllFreeJoints(mjModel model, mjData data, List<RDXMujocoCollisionShape> shapes)
   {
      for (RDXMujocoCollisionShape shape : shapes)
      {
         if (!shape.isDynamic())
            continue;
         int jointId = Mujoco.mj_name2id(model, Mujoco.mjOBJ_JOINT, shape.getJointName());
         if (jointId < 0)
            continue;
         writeFreeJoint(model, data, jointId, shape);
         simulatedObjectPoses.put(shape.getBodyName(), readFreeJoint(model, data, jointId));
      }
   }

   @Override
   public YoRegistry getYoRegistry()
   {
      return registry;
   }

   private void recompile(MujocoMultiBodyDynamicsWorld world,
                          List<RDXMujocoCollisionShape> shapes,
                          List<RDXMujocoArticulatedDynamics> articulated,
                          String structureKey)
   {
      try
      {
         if (baseWorldXml == null && !loadBaseWorldXml())
            return;

         copyMeshAssets(shapes, articulated);
         String xml = injectObjectGeoms(baseWorldXml, shapes, articulated);
         mjModel model = world.getModel();
         mjData data = world.getData();
         int nq = Math.toIntExact(model.nq());
         int nv = Math.toIntExact(model.nv());
         if (preservedNq < 0)
         {
            preservedNq = nq;
            preservedNv = nv;
         }
         Map<String, JointState> jointStates = snapshotJoints(model, data);
         double time = data.time();
         DoublePointer gravity = model.opt().gravity();
         double gravityX = gravity.get(0);
         double gravityY = gravity.get(1);
         double gravityZ = gravity.get(2);
         double timestep = world.getTimestep();

         world.dispose();
         world.compile(xml, worldXmlFile);

         mjModel recompiled = world.getModel();
         mjData recompiledData = world.getData();
         int fingerDofs = fingerJointCollisions.addedDofCount();
         int dynamicObjects = dynamicObjectCount(shapes);
         // A free joint is 7 qpos and 6 qvel. Articulated hinges and slides are 1 and 1 each.
         int articulatedDofs = articulatedDofCount(articulated);
         int expectedNq = preservedNq + fingerDofs + 7 * dynamicObjects + articulatedDofs;
         int expectedNv = preservedNv + fingerDofs + 6 * dynamicObjects + articulatedDofs;
         if (recompiled.nq() != expectedNq || recompiled.nv() != expectedNv)
         {
            physicsSyncBroken = true;
            LogTools.error("MuJoCo recompile nq/nv " + recompiled.nq() + "/" + recompiled.nv()
                           + " did not match the robot plus " + fingerDofs + " finger joint(s), "
                           + dynamicObjects + " free object(s), and " + articulated.size()
                           + " articulated object(s) with " + articulatedDofs + " joint(s) (" + expectedNq + "/" + expectedNv
                           + "). Robot state was not restored.");
            return;
         }

         // Finger hinges are inserted in the middle of the tree, so qpos is restored by joint name
         // rather than as a prefix of the old vector.
         restoreJoints(recompiled, recompiledData, jointStates);
         recompiledData.time(time);
         recompiled.opt().gravity().put(0, gravityX);
         recompiled.opt().gravity().put(1, gravityY);
         recompiled.opt().gravity().put(2, gravityZ);
         world.setTimestep(timestep);
         world.writeOptions(physicsEngine.getOptions());
         articulatedBindings.clear();
         // The mesh frame is only known after compiling, so place the collisions before the first
         // step rather than leaving them one tick off the visual.
         writePoses(recompiled, recompiledData, shapes);
         syncArticulated(recompiled, recompiledData, articulated, true);
         fingerJointCollisions.writeConfiguration(robot, recompiled, recompiledData);
         rebindJointAddresses(recompiled);
         Mujoco.mj_forward(recompiled, recompiledData);
         rebindDiagnostics(world);
         compiledStructureKey = structureKey;
         missingGeomRetries = 0;
         LogTools.info("MuJoCo environment now includes {} RDX object collision(s) and {} articulated object(s)", shapes.size(), articulated.size());
      }
      catch (RuntimeException | IOException exception)
      {
         physicsSyncBroken = true;
         LogTools.error("Failed to add RDX object collisions to MuJoCo: {}", exception.getMessage());
      }
   }

   private void writePoses(mjModel model, mjData data, List<RDXMujocoCollisionShape> shapes)
   {
      boolean missingGeom = false;
      for (RDXMujocoCollisionShape shape : shapes)
      {
         int bodyId = Mujoco.mj_name2id(model, Mujoco.mjOBJ_BODY, shape.getBodyName());
         int geomId = Mujoco.mj_name2id(model, Mujoco.mjOBJ_GEOM, shape.getName());
         if (shape.isDynamic())
         {
            int jointId = Mujoco.mj_name2id(model, Mujoco.mjOBJ_JOINT, shape.getJointName());
            if (bodyId < 0 || geomId < 0 || jointId < 0)
            {
               missingGeom = true;
               continue;
            }
            if (shape.isSelected())
               writeFreeJoint(model, data, jointId, shape);
            // Also record the held pose, so releasing the object starts from where it was held
            // rather than flashing back for a frame to where it was before it was selected
            simulatedObjectPoses.put(shape.getBodyName(), readFreeJoint(model, data, jointId));
            continue;
         }

         int mocapId = bodyId < 0 ? -1 : model.body_mocapid().get(bodyId);
         if (bodyId < 0 || geomId < 0 || mocapId < 0)
         {
            missingGeom = true;
            continue;
         }
         Orientation3DReadOnly orientation = shape.getPoseInWorld().getOrientation();
         quaternion.set(orientation);
         double x = shape.getPoseInWorld().getPosition().getX();
         double y = shape.getPoseInWorld().getPosition().getY();
         double z = shape.getPoseInWorld().getPosition().getZ();
         // Leave mesh_pos/mesh_quat alone. MuJoCo already applies that inertia-frame shift
         // when it places the geom, so writing it into the mocap pose rotates the collision
         // off the visual. The table's shift is a 120 degree axis swap.
         DoublePointer position = data.mocap_pos();
         position.put(mocapId * 3L, x);
         position.put(mocapId * 3L + 1, y);
         position.put(mocapId * 3L + 2, z);
         DoublePointer quat = data.mocap_quat();
         quat.put(mocapId * 4L, quaternion.getS());
         quat.put(mocapId * 4L + 1, quaternion.getX());
         quat.put(mocapId * 4L + 2, quaternion.getY());
         quat.put(mocapId * 4L + 3, quaternion.getZ());
      }
      if (!missingGeom)
      {
         missingGeomRetries = 0;
         return;
      }
      if (missingGeomRetries++ > 2)
      {
         physicsSyncBroken = true;
         LogTools.error("RDX collision geoms are still missing from MuJoCo after rebuild");
         return;
      }
      compiledStructureKey = "";
   }

   private boolean loadBaseWorldXml()
   {
      try
      {
         Field workingDirectoryField = MujocoPhysicsEngine.class.getDeclaredField("workingDirectory");
         workingDirectoryField.setAccessible(true);
         File workingDirectory = (File) workingDirectoryField.get(physicsEngine);
         if (workingDirectory == null)
            return false;
         worldXmlFile = new File(workingDirectory, "world.xml");
         if (!worldXmlFile.isFile())
            return false;
         baseWorldXml = Files.readString(worldXmlFile.toPath());
         return baseWorldXml.contains(WORLD_BODY_END);
      }
      catch (ReflectiveOperationException | IOException exception)
      {
         physicsSyncBroken = true;
         LogTools.error("Could not read the MuJoCo world XML to add RDX object collisions: {}", exception.getMessage());
         return false;
      }
   }

   private void copyMeshAssets(List<RDXMujocoCollisionShape> shapes, List<RDXMujocoArticulatedDynamics> articulated) throws IOException
   {
      File workingDirectory = worldXmlFile.getParentFile();
      for (RDXMujocoCollisionShape shape : shapes)
      {
         if (shape.getType() != RDXMujocoCollisionShape.Type.MESH)
            continue;
         copyMesh(workingDirectory, shape.getMeshResourcePath(), shape.getMeshFileName());
      }
      for (RDXMujocoArticulatedDynamics object : articulated)
      {
         for (Map.Entry<String, String> mesh : object.getMeshFiles().entrySet())
            copyMesh(workingDirectory, mesh.getValue(), mesh.getKey());
      }
   }

   private static void copyMesh(File workingDirectory, String sourcePath, String fileName) throws IOException
   {
      if (sourcePath == null)
         return;
      File source = new File(sourcePath);
      if (!source.isFile())
         throw new IOException("Convex collision mesh is missing: " + sourcePath);
      Files.copy(source.toPath(), new File(workingDirectory, fileName).toPath(), StandardCopyOption.REPLACE_EXISTING);
   }

   /**
    * The first compile names loaded boxes {@code terrain_0_<n>} after the ground geoms. Drop those
    * before injecting {@code rdx_*} geoms so a later rebuild does not stack a second copy.
    * Also drops the flat ground geoms when procedural ground replaces them.
    */
   private String withoutBakedObjectGeoms(String xml)
   {
      String[] lines = xml.split("\\R", -1);
      StringBuilder out = new StringBuilder();
      for (int i = 0; i < lines.length; i++)
      {
         Matcher matcher = FACTORY_TERRAIN_GEOM.matcher(lines[i]);
         if (matcher.find() && Integer.parseInt(matcher.group(1)) == 0
             && (environment.isFlatGroundReplaced() || Integer.parseInt(matcher.group(2)) >= groundCollisionShapeCount))
            continue;
         if (i > 0)
            out.append('\n');
         out.append(lines[i]);
      }
      return out.toString();
   }

   private String injectObjectGeoms(String baseXml,
                                    List<RDXMujocoCollisionShape> shapes,
                                    List<RDXMujocoArticulatedDynamics> articulated)
   {
      String xml = injectMeshAssets(withoutBakedObjectGeoms(baseXml), shapes, articulated);
      int end = xml.lastIndexOf(WORLD_BODY_END);
      if (end < 0)
         throw new IllegalStateException("MuJoCo world XML has no </worldbody>");

      StringBuilder geoms = new StringBuilder();
      if (!shapes.isEmpty())
      {
         geoms.append("    <!-- rdx-environment-collisions -->\n");
         for (RDXMujocoCollisionShape shape : shapes)
            geoms.append(toBodyXml(shape));
         geoms.append("    <!-- /rdx-environment-collisions -->\n");
      }
      if (!articulated.isEmpty())
      {
         geoms.append("    <!-- rdx-articulated-objects -->\n");
         for (RDXMujocoArticulatedDynamics object : articulated)
            object.appendBodies(geoms);
         geoms.append("    <!-- /rdx-articulated-objects -->\n");
      }
      xml = xml.substring(0, end) + geoms + xml.substring(end);
      xml = fingerJointCollisions.injectInto(xml, robot.getRobotDefinition());
      StringBuilder excludes = new StringBuilder();
      for (RDXMujocoArticulatedDynamics object : articulated)
         object.appendExcludes(excludes);
      if (excludes.isEmpty())
         return xml;

      StringBuilder contact = new StringBuilder();
      contact.append("  <contact>\n").append(excludes).append("  </contact>\n");
      int mujocoEnd = xml.lastIndexOf("</mujoco>");
      if (mujocoEnd < 0)
         throw new IllegalStateException("MuJoCo world XML has no </mujoco>");
      return xml.substring(0, mujocoEnd) + contact + xml.substring(mujocoEnd);
   }

   private static String injectMeshAssets(String baseXml,
                                          List<RDXMujocoCollisionShape> shapes,
                                          List<RDXMujocoArticulatedDynamics> articulated)
   {
      StringBuilder assets = new StringBuilder();
      for (RDXMujocoCollisionShape shape : shapes)
      {
         if (shape.getType() != RDXMujocoCollisionShape.Type.MESH)
            continue;
         assets.append("    <mesh name=\"").append(shape.getName()).append("_mesh\" file=\"")
               .append(shape.getMeshFileName()).append("\"/>\n");
      }
      for (RDXMujocoCollisionShape shape : shapes)
      {
         // Each surface filled down to its bottom is convex, so the convex hull MuJoCo collides with is exact
         for (int i = 0; i < shape.getTerrainSurfaces().size(); i++)
         {
            assets.append("    <mesh name=\"").append(shape.getName()).append("_surface").append(i).append("_mesh\" vertex=\"");
            for (Point3D vertex : shape.getTerrainSurfaces().get(i).vertices())
            {
               assets.append(fmt(vertex.getX())).append(' ').append(fmt(vertex.getY())).append(' ').append(fmt(vertex.getZ())).append(' ');
               assets.append(fmt(vertex.getX())).append(' ').append(fmt(vertex.getY())).append(' ')
                     .append(fmt(shape.getTerrainSurfaces().get(i).bottomZ())).append(' ');
            }
            assets.append("\"/>\n");
         }
      }
      for (RDXMujocoArticulatedDynamics object : articulated)
         object.appendAssets(assets);
      if (assets.isEmpty())
         return baseXml;

      int assetEnd = baseXml.lastIndexOf("</asset>");
      if (assetEnd >= 0)
         return baseXml.substring(0, assetEnd) + assets + baseXml.substring(assetEnd);

      int worldBody = baseXml.indexOf("<worldbody");
      if (worldBody < 0)
         throw new IllegalStateException("MuJoCo world XML has no <worldbody>");
      return baseXml.substring(0, worldBody) + "  <asset>\n" + assets + "  </asset>\n" + baseXml.substring(worldBody);
   }

   private static String toBodyXml(RDXMujocoCollisionShape shape)
   {
      Quaternion rotation = new Quaternion();
      rotation.set(shape.getPoseInWorld().getOrientation());
      String pose = "pos=\"" + fmt(shape.getPoseInWorld().getPosition().getX()) + " "
                    + fmt(shape.getPoseInWorld().getPosition().getY()) + " "
                    + fmt(shape.getPoseInWorld().getPosition().getZ()) + "\" quat=\""
                    + fmt(rotation.getS()) + " " + fmt(rotation.getX()) + " "
                    + fmt(rotation.getY()) + " " + fmt(rotation.getZ()) + "\"";
      if (shape.getType() == RDXMujocoCollisionShape.Type.TERRAIN)
      {
         // One mocap body, so dragging the terrain moves every piece. The first geom keeps the shape name the pose sync looks up.
         StringBuilder body = new StringBuilder("    <body name=\"" + shape.getBodyName() + "\" mocap=\"true\" " + pose + ">\n");
         int index = 0;
         for (TerrainBox box : shape.getTerrainBoxes())
         {
            body.append("      <geom class=\"terrain\" name=\"").append(index++ == 0 ? shape.getName() : shape.getName() + "_" + index)
                .append("\" type=\"box\" size=\"").append(fmt(box.sizeX() / 2.0)).append(' ').append(fmt(box.sizeY() / 2.0)).append(' ')
                .append(fmt(box.sizeZ() / 2.0)).append("\" pos=\"").append(fmt(box.x())).append(' ').append(fmt(box.y())).append(' ')
                .append(fmt(box.z())).append("\"/>\n");
         }
         for (int i = 0; i < shape.getTerrainSurfaces().size(); i++)
         {
            body.append("      <geom class=\"terrain\" name=\"").append(index++ == 0 ? shape.getName() : shape.getName() + "_" + index)
                .append("\" type=\"mesh\" mesh=\"").append(shape.getName()).append("_surface").append(i).append("_mesh\"/>\n");
         }
         return body.append("    </body>\n").toString();
      }

      String geometry;
      if (shape.getType() == RDXMujocoCollisionShape.Type.MESH)
         geometry = "type=\"mesh\" mesh=\"" + shape.getName() + "_mesh\"";
      else if (shape.getType() == RDXMujocoCollisionShape.Type.SPHERE)
         geometry = "type=\"sphere\" size=\"" + fmt(shape.getSizeX()) + "\"";
      else
         geometry = "type=\"box\" size=\"" + fmt(shape.getSizeX() / 2.0) + " "
                    + fmt(shape.getSizeY() / 2.0) + " " + fmt(shape.getSizeZ() / 2.0) + "\"";

      // Scenery stays mocap: contact forces cannot move it, and dragging still writes mocap_pos.
      // A manipulable object is a free body. Its mass is the object's mass, and contype/conaffinity
      // 3 lets it touch the robot, the ground, the scenery, and other free objects (terrain is 2/1,
      // so two terrain geoms never contact). A plain worldbody geom would keep a compile-time bounding box.
      if (!shape.isDynamic())
      {
         return "    <body name=\"" + shape.getBodyName() + "\" mocap=\"true\" " + pose + ">\n"
                + "      <geom class=\"terrain\" name=\"" + shape.getName() + "\" " + geometry + "/>\n"
                + "    </body>\n";
      }
      String mass = shape.getMass() > 0.0 ? " mass=\"" + fmt(shape.getMass()) + "\"" : "";
      return "    <body name=\"" + shape.getBodyName() + "\" " + pose + ">\n"
             + "      <freejoint name=\"" + shape.getJointName() + "\"/>\n"
             + "      <geom class=\"terrain\" contype=\"3\" conaffinity=\"3\" name=\"" + shape.getName() + "\""
             + mass + " " + geometry + "/>\n"
             + "    </body>\n";
   }

   private void writeFreeJoint(mjModel model, mjData data, int jointId, RDXMujocoCollisionShape shape)
   {
      int qadr = model.jnt_qposadr().get(jointId);
      int vadr = model.jnt_dofadr().get(jointId);
      quaternion.set(shape.getPoseInWorld().getOrientation());
      data.qpos().put(qadr, shape.getPoseInWorld().getPosition().getX());
      data.qpos().put(qadr + 1, shape.getPoseInWorld().getPosition().getY());
      data.qpos().put(qadr + 2, shape.getPoseInWorld().getPosition().getZ());
      data.qpos().put(qadr + 3, quaternion.getS());
      data.qpos().put(qadr + 4, quaternion.getX());
      data.qpos().put(qadr + 5, quaternion.getY());
      data.qpos().put(qadr + 6, quaternion.getZ());
      for (int i = 0; i < 6; i++)
         data.qvel().put(vadr + i, 0.0);
   }

   private static double[] readFreeJoint(mjModel model, mjData data, int jointId)
   {
      int qadr = model.jnt_qposadr().get(jointId);
      double[] pose = new double[7];
      for (int i = 0; i < 7; i++)
         pose[i] = data.qpos().get(qadr + i);
      return pose;
   }

   /** Copies the simulated collision pose back onto the visual, unless the user is dragging it. */
   private void applySimulatedObjectPose(RDXEnvironmentObject object)
   {
      if (!RDXInteractableObjectLibrary.isInteractable(object) || object.getIsSelected())
         return;
      String bodyName = "rdx_" + object.getPascalCasedName() + "_" + object.getObjectIndex() + "_body";
      double[] pose = simulatedObjectPoses.get(bodyName);
      if (pose == null)
         return;

      RigidBodyTransform collision = new RigidBodyTransform();
      Quaternion rotation = new Quaternion();
      rotation.set(pose[4], pose[5], pose[6], pose[3]);
      collision.getTranslation().set(pose[0], pose[1], pose[2]);
      collision.getRotation().set(rotation);

      RigidBodyTransform offset = new RigidBodyTransform();
      if (object.getConvexCollisionMeshFile() != null)
         offset.set(object.getRealisticModelOffset());
      else
         offset.set(object.getCollisionShapeOffset());
      offset.invert();
      collision.multiply(offset);
      if (collision.epsilonEquals(object.getObjectTransform(), CHANGE_EPSILON))
         return;
      object.setTransformToWorld(collision);
   }

   private static int dynamicObjectCount(List<RDXMujocoCollisionShape> shapes)
   {
      int count = 0;
      for (RDXMujocoCollisionShape shape : shapes)
      {
         if (shape.isDynamic())
            count++;
      }
      return count;
   }

   /** Matches the {@code rdx_<name>_<index>} base name each articulated snapshot uses. */
   private static String baseName(RDXEnvironmentObject object)
   {
      return "rdx_" + object.getPascalCasedName() + "_" + object.getObjectIndex();
   }

   private static int articulatedDofCount(List<RDXMujocoArticulatedDynamics> articulated)
   {
      int count = 0;
      for (RDXMujocoArticulatedDynamics object : articulated)
         count += object.getDegreesOfFreedom();
      return count;
   }

   private void syncArticulated(mjModel model,
                                mjData data,
                                List<RDXMujocoArticulatedDynamics> articulated,
                                boolean seedFromCommand)
   {
      for (RDXMujocoArticulatedDynamics object : articulated)
      {
         Object binding = articulatedBindings.get(object.getBaseName());
         if (binding == null)
         {
            binding = object.bind(model);
            if (binding == null)
            {
               if (seedFromCommand)
                  LogTools.warn("Articulated object {} is missing from the MuJoCo model", object.getBaseName());
               continue;
            }
            articulatedBindings.put(object.getBaseName(), binding);
         }
         simulatedArticulatedJoints.put(object.getBaseName(), object.syncJoints(model, data, binding, seedFromCommand));
      }
   }

   private RDXMujocoCollisionShape toCollisionShape(RDXEnvironmentObject object)
   {
      return toCollisionShape(object, warnedMissingHulls, warnedUnsupportedTypes);
   }

   /**
    * The collision MuJoCo simulates for {@code object}, in the world frame, or null when it has none.
    * The sets hold what was already warned about, so each warning is logged once.
    */
   public static RDXMujocoCollisionShape toCollisionShape(RDXEnvironmentObject object, Set<String> warnedMissingHulls, Set<String> warnedUnsupportedTypes)
   {
      Shape3DBasics geometry = object.getCollisionGeometryObject();
      if (geometry == null)
         return null;

      RigidBodyTransform collisionToWorld = new RigidBodyTransform();
      String name = "rdx_" + object.getPascalCasedName() + "_" + object.getObjectIndex();
      boolean dynamic = RDXInteractableObjectLibrary.isInteractable(object);
      double mass = object.getMass();
      boolean selected = object.getIsSelected();
      // Its collision geometry object is only the bounding box used for picking
      if (object instanceof RDXProceduralTerrainObject terrain)
         return new RDXMujocoCollisionShape(name, terrain.getCollisionBoxes(), terrain.getCollisionSurfaces(),
                                            new us.ihmc.euclid.geometry.Pose3D(terrain.getObjectTransform()), selected);
      File convexMesh = object.getConvexCollisionMeshFile();
      if (convexMesh != null)
      {
         collisionToWorld.set(object.getObjectTransform());
         collisionToWorld.multiply(object.getRealisticModelOffset());
         return new RDXMujocoCollisionShape(name, convexMesh.getAbsolutePath(), new us.ihmc.euclid.geometry.Pose3D(collisionToWorld),
                                            dynamic, mass, selected);
      }
      String convexResourcePath = RDXEnvironmentObject.collisionMeshResourcePath(object.getVisualResourcePath());
      if (convexResourcePath != null && warnedMissingHulls.add(convexResourcePath))
         LogTools.info("No collision mesh for {}. Using the primitive collision.", object.getVisualResourcePath());

      collisionToWorld.set(object.getObjectTransform());
      collisionToWorld.multiply(object.getCollisionShapeOffset());
      if (geometry instanceof Box3D box)
      {
         return new RDXMujocoCollisionShape(name,
                                                RDXMujocoCollisionShape.Type.BOX,
                                                box.getSizeX(),
                                                box.getSizeY(),
                                                box.getSizeZ(),
                                                new us.ihmc.euclid.geometry.Pose3D(collisionToWorld),
                                                dynamic, mass, selected);
      }
      if (geometry instanceof Sphere3D sphere)
      {
         return new RDXMujocoCollisionShape(name,
                                                RDXMujocoCollisionShape.Type.SPHERE,
                                                sphere.getRadius(),
                                                sphere.getRadius(),
                                                sphere.getRadius(),
                                                new us.ihmc.euclid.geometry.Pose3D(collisionToWorld),
                                                dynamic, mass, selected);
      }

      String typeName = geometry.getClass().getSimpleName();
      if (warnedUnsupportedTypes.add(typeName))
         LogTools.warn("RDX collision type {} is not copied into MuJoCo. Supported types are convex mesh, box, and sphere.", typeName);
      return null;
   }

   private void rebindDiagnostics(MujocoMultiBodyDynamicsWorld world)
   {
      try
      {
         bind(physicsEngine, "statistics", world);
         bind(physicsEngine, "contactPool", world);
      }
      catch (ReflectiveOperationException exception)
      {
         LogTools.warn("MuJoCo diagnostics were not rebound after adding RDX collisions: {}", exception.getMessage());
      }
   }

   private static void bind(MujocoPhysicsEngine engine, String fieldName, MujocoMultiBodyDynamicsWorld world) throws ReflectiveOperationException
   {
      Field field = MujocoPhysicsEngine.class.getDeclaredField(fieldName);
      field.setAccessible(true);
      Object diagnostics = field.get(engine);
      if (diagnostics == null)
         return;
      diagnostics.getClass().getMethod("bind", mjModel.class, mjData.class).invoke(diagnostics, world.getModel(), world.getData());
   }

   private static boolean same(List<RDXMujocoCollisionShape> current, List<RDXMujocoCollisionShape> next)
   {
      if (current.size() != next.size())
         return false;
      for (int i = 0; i < current.size(); i++)
      {
         if (!current.get(i).matches(next.get(i), CHANGE_EPSILON))
            return false;
      }
      return true;
   }

   private static String structureKey(List<RDXMujocoCollisionShape> shapes, List<RDXMujocoArticulatedDynamics> articulated)
   {
      StringBuilder key = new StringBuilder();
      for (RDXMujocoCollisionShape shape : shapes)
         key.append(shape.structureKey()).append('\n');
      for (RDXMujocoArticulatedDynamics object : articulated)
         key.append(object.structureKey()).append('\n');
      return key.toString();
   }

   /**
    * Finger hinges land in the middle of the kinematic tree, which shifts the qpos addresses of
    * every joint after the gripper. Rebuild the address map the torque controller uses, and the
    * body-id map the contact wrench readout uses, against the recompiled model.
    */
   private void rebindJointAddresses(mjModel model)
   {
      try
      {
         rebindJointAddressesUnsafe(model);
      }
      catch (ReflectiveOperationException exception)
      {
         throw new IllegalStateException("MuJoCo joint addresses were not rebound after adding the fingers", exception);
      }
   }

   private void rebindJointAddressesUnsafe(mjModel model) throws ReflectiveOperationException
   {
      MujocoMultiBodyRobot fresh = MujocoMultiBodyRobotFactory.registerJoints(robot.getRobotDefinition(), model);
      String robotName = robot.getRobotDefinition().getName();
      List<MujocoMultiBodyRobot> worldRobots = physicsEngine.getDynamicsWorld().getRobots();
      for (int i = 0; i < worldRobots.size(); i++)
      {
         if (robotName.equals(worldRobots.get(i).getRobotName()))
            worldRobots.set(i, fresh);
      }

      Field robotList = MujocoPhysicsEngine.class.getDeclaredField("robotList");
      robotList.setAccessible(true);
      List<?> wrappers = (List<?>) robotList.get(physicsEngine);
      for (Object wrapper : wrappers)
      {
         if (!(wrapper instanceof MujocoRobot mujocoRobot))
            continue;
         if (!robotName.equals(mujocoRobot.getRobotDefinition().getName()))
            continue;
         Field multiBody = MujocoRobot.class.getDeclaredField("mujocoMultiBodyRobot");
         multiBody.setAccessible(true);
         multiBody.set(mujocoRobot, fresh);

         Field mapField = MujocoRobot.class.getDeclaredField("mecanoBodyByMujocoId");
         mapField.setAccessible(true);
         @SuppressWarnings("unchecked")
         Map<Integer, SimRigidBodyBasics> bodyMap = (Map<Integer, SimRigidBodyBasics>) mapField.get(mujocoRobot);
         bodyMap.clear();
         for (SimJointBasics joint : robot.getAllJoints())
         {
            SimRigidBodyBasics body = joint.getSuccessor();
            if (body == null)
               continue;
            int bodyId = fresh.getBodyId(body.getName());
            if (bodyId >= 0)
               bodyMap.put(bodyId, body);
         }
      }
   }

   private static Map<String, JointState> snapshotJoints(mjModel model, mjData data)
   {
      Map<String, JointState> states = new LinkedHashMap<>();
      int count = Math.toIntExact(model.njnt());
      for (int jointId = 0; jointId < count; jointId++)
      {
         String name = jointName(model, jointId);
         if (name == null)
            continue;
         int type = model.jnt_type().get(jointId);
         int nq = type == Mujoco.mjJNT_FREE ? 7 : type == Mujoco.mjJNT_BALL ? 4 : 1;
         int nv = type == Mujoco.mjJNT_FREE ? 6 : type == Mujoco.mjJNT_BALL ? 3 : 1;
         int qadr = model.jnt_qposadr().get(jointId);
         int vadr = model.jnt_dofadr().get(jointId);
         double[] qpos = new double[nq];
         double[] qvel = new double[nv];
         for (int i = 0; i < nq; i++)
            qpos[i] = data.qpos().get(qadr + i);
         for (int i = 0; i < nv; i++)
            qvel[i] = data.qvel().get(vadr + i);
         states.put(name, new JointState(qpos, qvel));
      }
      return states;
   }

   private static void restoreJoints(mjModel model, mjData data, Map<String, JointState> states)
   {
      int count = Math.toIntExact(model.njnt());
      for (int jointId = 0; jointId < count; jointId++)
      {
         String name = jointName(model, jointId);
         JointState state = name == null ? null : states.get(name);
         if (state == null)
            continue;
         int qadr = model.jnt_qposadr().get(jointId);
         int vadr = model.jnt_dofadr().get(jointId);
         for (int i = 0; i < state.qpos.length; i++)
            data.qpos().put(qadr + i, state.qpos[i]);
         for (int i = 0; i < state.qvel.length; i++)
            data.qvel().put(vadr + i, state.qvel[i]);
      }
   }

   private static String jointName(mjModel model, int jointId)
   {
      BytePointer pointer = Mujoco.mj_id2name(model, Mujoco.mjOBJ_JOINT, jointId);
      if (pointer == null || pointer.isNull())
         return null;
      String name = pointer.getString();
      int nul = name.indexOf('\0');
      return nul < 0 ? name : name.substring(0, nul);
   }

   private static final class JointState
   {
      private final double[] qpos;
      private final double[] qvel;

      private JointState(double[] qpos, double[] qvel)
      {
         this.qpos = qpos;
         this.qvel = qvel;
      }
   }

   private static String fmt(double value)
   {
      return String.format(Locale.US, "%.8g", value);
   }
}
