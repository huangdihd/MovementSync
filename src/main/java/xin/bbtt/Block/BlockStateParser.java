package xin.bbtt.Block;

import com.google.gson.Gson;
import com.google.gson.reflect.TypeToken;
import lombok.Getter;
import org.jetbrains.annotations.NotNull;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.stream.Collectors;

public class BlockStateParser {
    private final TreeMap<Integer, BlockEntry> rangeMap = new TreeMap<>();
    private volatile BlockEntry[] entriesByState = new BlockEntry[0];
    private final Map<String, BlockEntry> nameToBlock = new java.util.HashMap<>();
    @Getter
    private static int blockStateRegistrySize = 0;
    public static BlockStateParser Instance = new BlockStateParser();

    private BlockStateParser() {}

    static {
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(
                Objects.requireNonNull(BlockStateParser.class.getClassLoader().getResourceAsStream("blocks.json")),
                StandardCharsets.UTF_8))) {
            Instance.loadJson(reader.lines().collect(Collectors.joining("\n")));
        } catch (Exception e) {
            throw new RuntimeException("Failed to load blocks.json", e);
        }
    }

    public void loadJson(String jsonContent) {
        int maxId = -1;
        Gson gson = new Gson();
        List<BlockEntry> entries = gson.fromJson(jsonContent, new TypeToken<List<BlockEntry>>(){}.getType());
        for (BlockEntry entry : entries) {
            rangeMap.put(entry.getMinStateId(), entry);
            nameToBlock.put(entry.getName(), entry);
            if (entry.getMaxStateId() > maxId) {
                maxId = entry.getMaxStateId();
            }
        }
        blockStateRegistrySize = maxId + 1;
        // Publish a complete lookup table; readers never observe a partially filled registry.
        int lastState = rangeMap.values().stream().mapToInt(BlockEntry::getMaxStateId).max().orElse(-1);
        BlockEntry[] lookup = new BlockEntry[lastState + 1];
        for (int stateId = 0; stateId < lookup.length; stateId++) {
            Map.Entry<Integer, BlockEntry> entry = rangeMap.floorEntry(stateId);
            if (entry != null && stateId <= entry.getValue().getMaxStateId()) lookup[stateId] = entry.getValue();
        }
        entriesByState = lookup;
    }

    public BlockEntry getBlockByStateId(int stateId) {
        Map.Entry<Integer, BlockEntry> floorEntry = rangeMap.floorEntry(stateId);
        if (floorEntry == null || stateId > floorEntry.getValue().getMaxStateId()) return null;
        return floorEntry.getValue();
    }

    public boolean isSolidBlock(int stateId) {
        BlockEntry entry = getBlockByStateId(stateId);
        return entry != null && "block".equals(entry.getBoundingBox());
    }

    /**
     * Whether the block with the given registry name (e.g. "stone") has a full
     * "block" bounding box. Use this to decide whether an inventory item is a
     * placeable solid block: item ids and block-state ids are separate
     * registries, so callers must resolve an item id to its name first rather
     * than feeding the item id into {@link #isSolidBlock(int)}.
     */
    public boolean isSolidBlockByName(String blockName) {
        BlockEntry entry = nameToBlock.get(blockName);
        return entry != null && "block".equals(entry.getBoundingBox());
    }

    /** The registry name of a state, without building its property map. */
    public String blockName(int stateId) {
        BlockEntry[] lookup = entriesByState;
        BlockEntry block = stateId >= 0 && stateId < lookup.length
                ? lookup[stateId] : getBlockByStateId(stateId);
        if (block == null) throw new UnknownBlockStateException(stateId);
        return block.getName();
    }

    public BlockState parseStateId(int stateId) {
        BlockEntry[] lookup = entriesByState;
        BlockEntry block = stateId >= 0 && stateId < lookup.length
                ? lookup[stateId] : getBlockByStateId(stateId);
        if (block == null) throw new UnknownBlockStateException(stateId);
        Map<String, String> properties = getProperties(stateId, block);

        return new BlockState(block.getName(), stateId, properties, block.getBoundingBox(), block.getHardness(), block.isDiggable(), block.getMaterial());
    }

    private static @NotNull Map<String, String> getProperties(int stateId, BlockEntry block) {
        int offset = stateId - block.getMinStateId();

        Map<String, String> properties = new LinkedHashMap<>();
        List<BlockEntry.StateProperty> states = block.getStates();

        if (states != null && !states.isEmpty()) {
            for (int i = states.size() - 1; i >= 0; i--) {
                BlockEntry.StateProperty prop = states.get(i);
                int numValues = prop.getNum_values();

                int valueIndex = offset % numValues;
                properties.put(prop.getName(), prop.getValueAt(valueIndex));

                offset /= numValues;
            }
        }
        return properties;
    }
}
