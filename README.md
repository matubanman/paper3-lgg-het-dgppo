# Paper 3 LGG-Het-DGPPO

Standalone code repository for the third-paper extension of LoS-DGPPO. The project studies communication-free heterogeneous leader-follower navigation and compares a stateless smooth LoS-Gabriel graph with the Boolean RWPC controller.

The implementation, evaluation commands, analytical simulator, checkpoints, paper source, and reproduction notes are in [`paper3/README.md`](paper3/README.md).

## Setup

```bash
python3 -m pip install -e .
```

For a CUDA-enabled JAX installation, use the JAX package matching the local CUDA version. CPU evaluation is supported.

## License

MIT License.
