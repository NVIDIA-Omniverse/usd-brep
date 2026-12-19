# USD BRep

Boundary representation (BRep) solid modeling, with native import and export of
BRep data to and from [OpenUSD](https://openusd.org/).

```bash
pip install usd-brep
```

```python
import usd_brep

sphere = usd_brep.primitives.create_sphere((0.0, 0.0, 0.0), 1.0)
box = usd_brep.primitives.create_box((0.0, 0.0, 0.0), 1.0, 1.0, 1.0)
cut = usd_brep.booleans.boolean_difference(sphere, box)  # a sphere missing one octant

usd_brep.usd.export_brep(cut, "cut.usda")
(brep,) = usd_brep.usd.import_breps("cut.usda")
```

Operations are grouped into submodule attributes — `primitives`, `curves`,
`surfaces`, `booleans`, `sweeps`, `fillets`, `offset`, `io`, `brep_ops`,
`stitching`, `usd` and more.

## Requirements

- CPython 3.12, 64-bit
- Windows or Linux (x86_64, aarch64)
- On Windows, the
  [Microsoft Visual C++ Redistributable](https://learn.microsoft.com/cpp/windows/latest-supported-vc-redist)

## OpenUSD

The wheel runs on the OpenUSD 26.08 runtime of
[usd-exchange](https://pypi.org/project/usd-exchange/), which `pip` installs with
it, so `pxr` is available too. It bundles no OpenUSD of its own: the process loads
one OpenUSD runtime, shared with `pxr`, usd-exchange and the tools built on it,
whichever is imported first.

Do not install `usd-core` in the same environment. It installs into the same `pxr`
package as usd-exchange, so whichever is installed second overwrites the other's files.

## Validation

`pip install "usd-brep[validation]"` adds
[usd-validation-nvidia](https://pypi.org/project/usd-validation-nvidia/), running on
the same usd-exchange OpenUSD, and registers the PrelimBrep schema rules (`BrepUsdSchemaValidator`)
with it, so they run with the standard rules:

```bash
nvidia_usd_validate model.usda
```

The rules run in the validator's OpenUSD and do not import `usd_brep`. They use the
omniSolid schema bundled in this wheel unless `OMNISOLID_PLUGIN_PATH` points to another
copy. To run them without the plugin system, call `brep_usdschema_validator.register_all()`, or
use `brep_usdschema_validator.usdschema_validate_file()`.

## Healing

`usd-brep-heal input.usda output.usda` heals the PrelimBrep prims in a scene and writes the
result to a new file; it runs `usd_brep.usd.heal_file`.

## Geometry validation

`usd_brep.usd.validate_geometry_file` runs the kernel's `SmBrep::AssertValid` on the Breps
of each PrelimBrep prim (geometry and topology); prims that share instanced geometry are checked once. It does not check the PrelimBrep schema rules
that `brep_usdschema_validator` checks. An invalid Brep is returned as a result (`ok` is `False`), not raised.

```python
import usd_brep.usd

for result in usd_brep.usd.validate_geometry_file("model.usda"):
    print(result.prim_path, result.ok)
    for failure in result.failures:
        print(" ", failure)
```

`usd-brep-validate-geometry model.usda [--level N]` does the same from a shell. It prints a line
per prim and exits 0 when every Brep is valid, 1 when any is invalid and 2 when the file cannot be checked.

## Offline documentation

Operation guides (`operations/INDEX.md`), error-code docs (`docs/errors.md`), and the agent skill (`skills/smlib-python-api-use/SKILL.md`) ship inside `Path(usd_brep.__file__).parent` (examples importing `_omni_solid` apply identically to `usd_brep`).

## License

Apache-2.0. See the LICENSE file included in the distribution.
