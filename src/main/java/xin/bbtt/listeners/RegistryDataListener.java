package xin.bbtt.listeners;

import lombok.Getter;
import org.cloudburstmc.nbt.NbtMap;
import org.geysermc.mcprotocollib.network.Session;
import org.geysermc.mcprotocollib.network.event.session.SessionAdapter;
import org.geysermc.mcprotocollib.network.packet.Packet;
import org.geysermc.mcprotocollib.protocol.packet.configuration.clientbound.ClientboundRegistryDataPacket;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;

public class RegistryDataListener extends SessionAdapter {
    @Getter
    private static volatile int biomeRegistrySize = -1;
    private static volatile List<String> biomeNames = List.of();
    
    @Getter
    private static final Map<String, Integer> enchantmentIds = new HashMap<>();
    
    @Getter
    private static final Map<Integer, String> networkIdToEnchantmentName = new HashMap<>();

    private static final List<NbtMap> dimensionTypes = new ArrayList<>();
    private static int currentDimensionIndex = 0;

    private static final Logger log = LoggerFactory.getLogger(RegistryDataListener.class.getSimpleName());

    @Override
    public void packetReceived(Session session, Packet packet) {
        if (!(packet instanceof ClientboundRegistryDataPacket registryPacket)) return;
        String registryName = registryPacket.getRegistry().asString();

        if (registryName.equals("minecraft:worldgen/biome")) {
            List<String> names = new ArrayList<>(registryPacket.getEntries().size());
            for (var entry : registryPacket.getEntries()) {
                names.add(entry.getId().asString());
            }
            biomeNames = List.copyOf(names);
            biomeRegistrySize = names.size();
            log.debug("Got biomeRegistrySize: {}", biomeRegistrySize);
        } else if (registryName.equals("minecraft:enchantment")) {
            int index = 0;
            for (var entry : registryPacket.getEntries()) {
                String name = entry.getId().asString();
                enchantmentIds.put(name, index);
                networkIdToEnchantmentName.put(index, name);
                index++;
            }
            log.debug("Loaded {} enchantments from registry", enchantmentIds.size());
        } else if (registryName.equals("minecraft:dimension_type")) {
            dimensionTypes.clear();
            int index = 0;
            for (var entry : registryPacket.getEntries()) {
                NbtMap data = entry.getData();
                // Entries with null data (known packs) must still occupy their slot:
                // the dimension id from login/respawn is an index into the full registry.
                dimensionTypes.add(data);
                if (data != null) {
                    log.debug("Dimension type [{}]: {} → min_y={}, height={}",
                            index, entry.getId(), data.getInt("min_y"), data.getInt("height"));
                }
                index++;
            }
        }
    }

    /** Returns the registry name for a server biome network ID, or empty if unknown. */
    public static Optional<String> getBiomeName(int networkId) {
        List<String> names = biomeNames;
        return networkId >= 0 && networkId < names.size()
                ? Optional.of(names.get(networkId)) : Optional.empty();
    }

    static void setCurrentDimension(int index) {
        currentDimensionIndex = index;
    }

    /** Dimension metadata selected by the existing login/respawn registry index. */
    public static boolean hasCeiling() {
        NbtMap data = currentDimensionData();
        return data != null && data.getBoolean("has_ceiling", false);
    }

    /** Gameplay/portal height limit, NOT a collision surface or roof altitude. */
    public static int getLogicalHeight() {
        NbtMap data = currentDimensionData();
        return data != null && data.containsKey("logical_height")
                ? data.getInt("logical_height") : getMaxWorldY() - getMinWorldY() + 1;
    }

    private static NbtMap currentDimensionData() {
        return currentDimensionIndex >= 0 && currentDimensionIndex < dimensionTypes.size()
                ? dimensionTypes.get(currentDimensionIndex) : null;
    }

    /** Height bounds parsed from one dimension entry, reused while that entry is current. */
    private record Bounds(NbtMap data, int minY, int maxY) {}
    private static volatile Bounds bounds;

    /** Collision and planning code asks per block; the entry only changes with the registry. */
    private static Bounds bounds() {
        NbtMap data = currentDimensionData();
        Bounds cached = bounds;
        if (cached != null && cached.data() == data) return cached;
        int min = -64, max = 319; // fallback for vanilla overworld
        if (data != null && data.containsKey("min_y")) {
            min = data.getInt("min_y");
            if (data.containsKey("height")) max = min + data.getInt("height") - 1;
        }
        Bounds fresh = new Bounds(data, min, max);
        bounds = fresh;
        return fresh;
    }

    public static int getMinWorldY() {
        return bounds().minY();
    }

    public static int getMaxWorldY() {
        return bounds().maxY();
    }
}
