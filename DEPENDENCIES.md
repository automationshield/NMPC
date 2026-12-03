# Dependency provenance

The [official acados submodule](https://github.com/acados/acados/tree/7e1d1152c1babd6ea04af1c9d73444fe8381057b) supplies the runtime and code-generation interfaces. The project uses the HPIPM, BLASFEO and JSONLab revisions pinned by acados. [UPSTREAM.lock.json](ports/acados/UPSTREAM.lock.json) records their revisions and the checksums of the STM32 build adaptations.

The [project patch](ports/acados/stm32-and-codegen.patch) is applied to an export under `build/acados/`. It supplies a Cortex-M7 cycle-counter timer, resets detailed SQP-RTI timing counters between calls and supports paths with spaces in the MATLAB and Python template renderers. The upstream checkout retains its original contents.

The Windows renderer in `ports/acados/bin/` is used for host-side generation. Its source revision and executable checksum are recorded in the lock file. The same port directory supplies the generic BLASFEO target header and the HPIPM host configuration in `lib/link_libs.json`.

Licenses are defined by each component's files and source notices:

- acados: `acados/LICENSE`.
- BLASFEO: `acados/external/blasfeo/LICENSE.txt` (or the upstream license filename in that folder).
- HPIPM: `acados/external/hpipm/LICENSE.txt`.
- JSONLab: its upstream license and source headers in `acados/external/jsonlab`.
- STM32 HAL, BSP and CMSIS: license files and individual headers under `FurutaShield/Firmware/Drivers`.
- CasADi-generated sources retain their generated copyright and licensing notices. CasADi distributions are installed separately for generation.

The integration code and documentation use [CC BY-NC-ND 4.0](LICENSE), the same license as [AutomationShield](https://github.com/automationshield/AutomationShield/blob/master/LICENSE). Third-party components retain the licenses and copyright notices listed above.
