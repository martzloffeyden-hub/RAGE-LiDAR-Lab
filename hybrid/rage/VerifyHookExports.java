// Corroborate the three documented bridge exports against Ghidra's PE loader.
//@category Analysis

import java.io.BufferedWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.HashMap;
import java.util.Map;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.Address;
import ghidra.program.model.address.AddressIterator;
import ghidra.program.model.mem.MemoryBlock;
import ghidra.program.model.symbol.Symbol;

public class VerifyHookExports extends GhidraScript {
    @Override
    public void run() throws Exception {
        String[] args = getScriptArgs();
        if (args.length != 1) throw new IllegalArgumentException("Expected an output TSV path");
        String[] names = {"?nativeInit@@YAX_K@Z", "?nativePush64@@YAX_K@Z", "?nativeCall@@YAPEA_KXZ"};
        Map<String, Address> found = new HashMap<>();
        AddressIterator entries = currentProgram.getSymbolTable().getExternalEntryPointIterator();
        while (entries.hasNext()) {
            Address entry = entries.next();
            for (Symbol symbol : currentProgram.getSymbolTable().getSymbols(entry)) {
                for (String name : names) {
                    if (name.equals(symbol.getName())) found.put(name, entry);
                }
            }
        }
        try (BufferedWriter output = Files.newBufferedWriter(Paths.get(args[0]), StandardCharsets.UTF_8)) {
            output.write("export\texecutable\tinitialized\n");
            for (String name : names) {
                Address address = found.get(name);
                if (address == null) throw new IllegalStateException("Export not loaded: " + name);
                MemoryBlock block = currentProgram.getMemory().getBlock(address);
                boolean executable = block != null && block.isExecute();
                boolean initialized = block != null && block.isInitialized();
                if (!executable || !initialized) throw new IllegalStateException("Non-code export: " + name);
                output.write(name + "\t" + executable + "\t" + initialized + "\n");
            }
        }
    }
}
