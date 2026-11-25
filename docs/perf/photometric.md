# Photometric refinement: what is known

The go/no-go is decided: **no-go**, with measured numbers, in `docs/adr/0003-photometric-refinement.md`.

`librecam/photometric.hpp` is a prototype of direct-method refinement: camera poses are moved until
the pixel intensities around each 3D point match their appearance in a reference frame, with a
gain and bias per frame for exposure and a Huber loss against highlights. It projects through the
lens model.

## Measured (synthetic textured wall, `tests/core/photometric_test.cpp`)

| Case | Starting error | Result |
|---|---|---|
| Plain start, off by about 2 px | 1.9 px mean reprojection | below 0.3 px |
| Exposure change (gain 0.8 to 1.25, bias -0.05 to +0.06) | same | below 0.3 px; gains and biases recovered; with exposure switched off the error is more than twice as large |
| 4 percent of the image covered by saturated specular blobs | same | below 0.4 px with the robust loss; worse with a squared loss |
| Barrel distortion in the images | same | below 0.4 px through the lens model; more than 1.5 times worse if the lens is ignored |

These are the two requirements of the photometric refinement that can be tested without real footage: robust to exposure
change and to specular outliers, and projecting through the lens model.

## Not known

**Whether it improves the gated metrics of the hard-shot corpus.** The corpus is synthetic tracks
without images, so there is nothing for a direct method to look at, and its first requirement
(improve the gated metrics on the textured subset by a stated margin or be removed from the build)
cannot be evaluated. Until the corpus has rendered or real frames with truth, whether to adopt it cannot be decided
on evidence. What would settle it: rendered textured sequences for the existing hard cases (pure
pan, planar, low parallax, zoom), solved by the feature pipeline and then refined, scored on the
same pose metrics as the S07 gate.

## Limits of the prototype

- The 3D points and the intrinsics are held fixed; only poses, gains and biases move.
- The patch around a point moves rigidly with it in the image: no warp, so it suits small motion and
  surfaces that face the camera. Strong perspective change would need a per-patch affine warp.
- Cost: numeric differentiation of a bicubic sampler. It is built with `-O2` even in debug and the
  tests take about 100 CPU-seconds in total; a real shot of thousands of points would want analytic
  image gradients and a coarse-to-fine pyramid.
- Starting poses must already be close (a few pixels). It refines a feature solve; it does not
  replace it.
