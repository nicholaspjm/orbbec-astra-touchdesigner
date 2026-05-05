# OpenNI2 Redistributables

These binaries are not committed to the repo — Orbbec's redistribution terms are permissive but worth pointing you upstream rather than mirroring. Drop them into this folder once.

## Where to get it

1. Go to the Orbbec developer downloads page (search: **"Orbbec OpenNI2 SDK Windows"**, or visit `developer.orbbec.com`).
2. Download the **OpenNI2 SDK (Windows x64)** archive.
3. From the archive, copy the contents of `Redist\` into this folder.

## Expected layout

After populating, this folder should look like:

```
Redist/
├── OpenNI2.dll
├── OpenNI.ini
└── OpenNI2/
    └── Drivers/
        ├── OniFile.dll
        ├── orbbec.dll
        └── (other driver DLLs shipped by Orbbec)
```

The script auto-loads from this directory via `openni2.initialize(dll_directories=REDIST)` — no extra `PYTHONPATH` or env-var setup needed.

## macOS / Linux

The same SDK ships `.dylib` / `.so` equivalents. The Python `primesense` binding is platform-agnostic; just replace the DLLs with the right binaries for your OS and the script will pick them up.
