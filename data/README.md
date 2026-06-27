# Data

The project runs without external datasets. Generate synthetic benchmark cases:

```bash
./build/generate_synthetic_cases data/synthetic
```

Supported input formats:

- ASCII PCD with `x y z` or `x y z r g b`
- ASCII PLY with vertex rows containing `x y z` or `x y z r g b`
- KITTI-style `.bin` records containing `float32 x y z intensity`
- Plain `.xyz`, `.txt`, or `.csv` rows with `x y z`

