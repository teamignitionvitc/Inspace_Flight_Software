import struct
import sys

# UF2 Constants
UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END    = 0x0AB16F30
UF2_FLAG_FAMILY_ID = 0x00002000
RP2040_FAMILY_ID = 0xe48bff56

def convert_bin_to_uf2(bin_path, uf2_path):
    with open(bin_path, "rb") as f:
        bin_data = f.read()
        
    num_blocks = (len(bin_data) + 255) // 256
    
    with open(uf2_path, "wb") as out:
        for block_no in range(num_blocks):
            # Extract 256-byte chunk
            start = block_no * 256
            chunk = bin_data[start:start+256]
            
            # Pad chunk with zeros if it's the last block and less than 256 bytes
            if len(chunk) < 256:
                chunk = chunk + b"\x00" * (256 - len(chunk))
                
            # Block target address in RP2040 Flash (starts at 0x10000000)
            target_addr = 0x10000000 + (block_no * 256)
            
            # Format block header (32 bytes)
            header = struct.pack(
                "<IIIIIIII",
                UF2_MAGIC_START0,
                UF2_MAGIC_START1,
                UF2_FLAG_FAMILY_ID,
                target_addr,
                256, # Payload size
                block_no,
                num_blocks,
                RP2040_FAMILY_ID
            )
            
            # Pad to 512 bytes minus 4 bytes for magic end
            padding = b"\x00" * 220
            
            # Magic end (4 bytes)
            footer = struct.pack("<I", UF2_MAGIC_END)
            
            # Write complete 512-byte block
            out.write(header + chunk + padding + footer)
            
    print(f"Successfully converted {bin_path} to {uf2_path} ({num_blocks} blocks).")

if __name__ == "__main__":
    if len(sys.argv) < 3:
        print("Usage: python bin2uf2.py <input.bin> <output.uf2>")
        sys.exit(1)
    convert_bin_to_uf2(sys.argv[1], sys.argv[2])
