## Usage

```text
<validator-binary> <input-path> <solution-path>
```

- **Valid solution:** prints `Valid solution. Total time: <score>` and exits with code `0`.
- **Invalid solution:** prints the first violated constraint to stderr and exits with a non-zero status code.

## First-Time Setup by Platform

Because these binaries are cross-compiled and not signed with a paid developer certificate, your operating system may require a one-time setup step after downloading them.

### macOS

Replace `validator-macos-aarch64` with `validator-macos-x86_64` on Intel Macs.

1. Make the binary executable (often stripped when downloaded or unzipped):
   ```bash
   chmod +x ./validator-macos-aarch64
   ```
2. Remove the macOS Gatekeeper quarantine attribute (if downloaded via a browser):
   ```bash
   xattr -d com.apple.quarantine ./validator-macos-aarch64
   ```
   *(If macOS prints `No such xattr: com.apple.quarantine`, you can ignore it.)*
3. Ad-hoc sign the binary (required on Apple Silicon if macOS kills cross-compiled binaries with `killed` / `SIGKILL`):
   ```bash
   codesign --force --sign - ./validator-macos-aarch64
   ```
4. Run the validator:
   ```bash
   ./validator-macos-aarch64 path/to/instance.json path/to/solution.json
   ```

If macOS still blocks execution on the first run, open **System Settings → Privacy & Security**, scroll down to the blocked binary notice, click **Allow Anyway**, and run it again.

### Linux

Replace `validator-linux-x86_64` with `validator-linux-aarch64` on ARM64 systems.

1. Make the binary executable:
   ```bash
   chmod +x ./validator-linux-x86_64
   ```
2. Run the validator (statically linked with musl, so no extra runtime libraries are required):
   ```bash
   ./validator-linux-x86_64 path/to/instance.json path/to/solution.json
   ```

### Windows

Replace `validator-windows-x86_64.exe` with `validator-windows-aarch64.exe` on ARM64 devices.

1. If Windows blocks the downloaded executable (SmartScreen / Mark-of-the-Web), unblock it in PowerShell:
   ```powershell
   Unblock-File .\validator-windows-x86_64.exe
   ```
   *(Alternatively, right-click the file → **Properties** → check **Unblock**, or click **More info → Run anyway** in the SmartScreen prompt.)*
2. Run the validator:
   ```powershell
   .\validator-windows-x86_64.exe path\to\instance.json path\to\solution.json
   ```
