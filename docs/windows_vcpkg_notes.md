# Windows vcpkg Notes

The verified Windows workflow uses Visual Studio Build Tools, CMake, and vcpkg installed on `F:`.

If the Windows user profile path contains non-ASCII characters, MSVC may fail during vcpkg or CMake try-compile checks with an error involving `c1.dll`. Use an ASCII temporary directory before running vcpkg, CMake, or the smoke test:

```powershell
New-Item -ItemType Directory -Force F:\tmp
set TEMP=F:\tmp
set TMP=F:\tmp
```

Recommended setup:

```powershell
git clone https://github.com/microsoft/vcpkg.git F:\vcpkg
F:\vcpkg\bootstrap-vcpkg.bat
cd F:\Robust-ICP-NDT-Registration-Lab
F:\vcpkg\vcpkg.exe install --triplet x64-windows
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=F:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release -j 8
ctest --test-dir build -C Release --output-on-failure
```
