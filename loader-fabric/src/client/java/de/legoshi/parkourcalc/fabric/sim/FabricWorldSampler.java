package de.legoshi.parkourcalc.fabric.sim;

import de.legoshi.parkourcalc.core.autosolver.AutoSolverSource;
import de.legoshi.parkourcalc.core.autosolver.PhysicsProfile;
import de.legoshi.parkourcalc.core.autosolver.SolverState;
import de.legoshi.parkourcalc.core.autosolver.WorldSnapshot;
import net.minecraft.client.Minecraft;
import net.minecraft.client.player.LocalPlayer;
import net.minecraft.core.BlockPos;
import net.minecraft.tags.BlockTags;
import net.minecraft.tags.FluidTags;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.Blocks;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.material.FluidState;
import net.minecraft.world.phys.AABB;
import net.minecraft.world.phys.BlockHitResult;
import net.minecraft.world.phys.Vec3;

import java.util.List;

public final class FabricWorldSampler implements AutoSolverSource {

private static final int MAX_BLOCKS = 4_000_000;

@Override
public boolean available() {
Minecraft mc = Minecraft.getInstance();
return mc.level != null && mc.player != null;
}

@Override
public SolverState playerState() {
SolverState s = new SolverState();
LocalPlayer player = Minecraft.getInstance().player;
if (player == null) return s;
Vec3 movement = player.getDeltaMovement();
s.x = player.getX();
s.y = player.getY();
s.z = player.getZ();
s.vx = movement.x;
s.vy = movement.y;
s.vz = movement.z;
s.yaw = player.getYRot();
s.onGround = player.onGround();
s.sprinting = player.isSprinting();
s.crouching = player.isCrouching();
return s;
}

@Override
public PhysicsProfile profile() {
return PhysicsProfile.modern();
}

@Override
public WorldSnapshot capture(double x0, double y0, double z0, double x1, double y1, double z1) {
Level level = Minecraft.getInstance().level;
if (level == null) return null;
int minX = (int) Math.floor(Math.min(x0, x1) - 1.0);
int minY = (int) Math.floor(Math.min(y0, y1));
int minZ = (int) Math.floor(Math.min(z0, z1) - 1.0);
int maxX = (int) Math.floor(Math.max(x0, x1) + 1.0);
int maxY = (int) Math.floor(Math.max(y0, y1));
int maxZ = (int) Math.floor(Math.max(z0, z1) + 1.0);
int sizeX = maxX - minX + 1;
int sizeY = maxY - minY + 1;
int sizeZ = maxZ - minZ + 1;
if (sizeX <= 0 || sizeY <= 0 || sizeZ <= 0) return null;
if ((long) sizeX * (long) sizeY * (long) sizeZ > MAX_BLOCKS) return null;
WorldSnapshot.Builder builder = WorldSnapshot.builder(minX, minY, minZ, sizeX, sizeY, sizeZ);
BlockPos.MutableBlockPos pos = new BlockPos.MutableBlockPos();
for (int y = minY; y <= maxY; y++) {
for (int z = minZ; z <= maxZ; z++) {
for (int x = minX; x <= maxX; x++) {
if (!level.hasChunk(x >> 4, z >> 4)) continue;
pos.set(x, y, z);
BlockState state = level.getBlockState(pos);
boolean climbable = state.is(BlockTags.CLIMBABLE);
boolean web = state.is(Blocks.COBWEB);
FluidState fluid = state.getFluidState();
int flags = 0;
if (climbable) flags |= WorldSnapshot.FLAG_CLIMBABLE;
if (web) flags |= WorldSnapshot.FLAG_COBWEB;
if (!fluid.isEmpty()) {
float height = fluid.getHeight(level, pos);
boolean water = fluid.is(FluidTags.WATER);
if (water) flags |= WorldSnapshot.FLAG_WATER;
else flags |= WorldSnapshot.FLAG_LAVA;
builder.fluid(x, y, z, height, water);
}
builder.block(x, y, z, state.getBlock().getFriction(), state.getBlock().getSpeedFactor(), flags);
List<AABB> boxes = state.getCollisionShape(level, pos).toAabbs();
for (int i = 0; i < boxes.size(); i++) {
AABB box = boxes.get(i);
builder.collisionBox(x + box.minX, y + box.minY, z + box.minZ, x + box.maxX, y + box.maxY, z + box.maxZ);
}
}
}
}
return builder.build();
}
}