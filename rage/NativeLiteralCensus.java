// Searches the initialized PE blocks loaded by Ghidra. The script never disassembles or invokes the target.
// @category RAGE

import java.io.PrintWriter;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import ghidra.app.script.GhidraScript;
import ghidra.program.model.address.Address;
import ghidra.program.model.mem.Memory;
import ghidra.program.model.mem.MemoryBlock;

public class NativeLiteralCensus extends GhidraScript {
    public void run() throws Exception {
        String[] args = getScriptArgs();
        if (args.length != 2) {
            throw new IllegalArgumentException("Expected literal list and report paths");
        }
        Memory memory = currentProgram.getMemory();
        try (PrintWriter out = new PrintWriter(args[1], "UTF-8")) {
            out.println("native\tsection\tmatches");
            for (String line : Files.readAllLines(Path.of(args[0]))) {
                String[] fields = line.strip().split("\\s+");
                long value = Long.parseUnsignedLong(fields[1], 16);
                byte[] bytes = ByteBuffer.allocate(8).order(ByteOrder.LITTLE_ENDIAN).putLong(value).array();
                for (MemoryBlock block : memory.getBlocks()) {
                    if (!block.isInitialized() || !block.isLoaded() || block.getSize() < bytes.length) continue;
                    Address at = block.getStart(), last = block.getEnd().subtract(bytes.length - 1);
                    int count = 0;
                    while (at.compareTo(last) <= 0) {
                        monitor.checkCancelled();
                        Address hit = memory.findBytes(at, block.getEnd(), bytes, null, true, monitor);
                        if (hit == null || hit.compareTo(last) > 0) break;
                        ++count;
                        at = hit.add(bytes.length);
                    }
                    out.printf("%s\t%s\t%d%n", fields[0], block.getName(), count);
                }
            }
            if (out.checkError()) throw new java.io.IOException("Failed to write census");
        }
    }
}
