package us.ihmc.rdx.simulation.environment.object.objects;

import us.ihmc.rdx.simulation.environment.object.RDXEnvironmentObjectFactory;

/**
 * The mirror image of {@link RDXArticulatedDoorObject}: same frame, panel, lever and physics, with the
 * hinge on the other side of the frame and the panel swinging the other way. Where the articulated door
 * placed facing a robot is a push door with the handle on the right, this one is a push door with the
 * handle on the left; turned around, a pull door with the handle on the right.
 */
public class RDXMirroredArticulatedDoorObject extends RDXArticulatedDoorObject
{
   public static final String NAME = "Mirrored Articulated Door";
   public static final RDXEnvironmentObjectFactory FACTORY = new RDXEnvironmentObjectFactory(NAME, RDXMirroredArticulatedDoorObject.class);

   public RDXMirroredArticulatedDoorObject()
   {
      super(NAME, FACTORY, true);
   }
}
