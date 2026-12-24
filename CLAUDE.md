# OmaMake: standing goals (read first, every session)

These are the owner's goals for the whole project. They apply to every change, in every session, on every machine.
Details and history are in ENGINE-HANDOFF.md (start with its ABSOLUTE RULES on privacy) and HANDOFF.md.

## 1. Heavy and Lite must be fully interchangeable (parity)

OmaMake has two geometry engines:
- **Heavy:** OpenCascade, exact smooth surfaces.
- **Lite:** TrueCurve, the Manifold fork, which keeps true curves in the model and draws them as triangles.

The goal is that you can work on a design, swap Heavy out for Lite, and everything does exactly the same thing:
- the same operations, options and results;
- the same geometry in the exported STEP file.

Lite may differ only in how the model is **drawn** (triangles, lighter rendering), to save memory, CPU and GPU. Anything
that makes the model's geometry must match Heavy. A Lite result that differs from Heavy's is a bug, unless it is only
the drawing.

- Every new feature goes into both engines together.
- Judge every feature or fix in both engines by comparing geometry (volume, area, face types, the exported STEP), not
  pictures alone.
- The both-engine check is `history/tools/parity/` (PARITY.md there lists the current gaps). Run it after engine
  changes.

## 2. From the weakest machine to the strongest

- **Must run:** on very low-end PCs, such as an Intel N200 laptop, and a planned test machine with 4 GB RAM, a slower
  CPU and maybe no real GPU.
- **Must still use:** strong machines fully, with prettier graphics and faster work.
- Weigh memory, CPU and GPU cost for every change.

## 3. Fast to install, fast to work on

- Installing should take seconds, like Omarchy's own install, not a long build.
- We are in early development, so edit, build and test must take minutes.
- Fast operation matters for every change.

## 4. Tests must check real geometry

- State the expected geometry first.
- Check the actual shape: volume, faces and pictures, in both engines.
- Never claim a pass without a check behind it.
- Keep tests fast. Slow tests that pass wrong shapes waste the owner's time.

## 5. Shipping

- Commit and push only on the owner's word.
- Push to both remotes at once (`git push origin main` goes to GitHub and GitLab).
- Then refresh the pCloud bundle (see ENGINE-HANDOFF.md / HANDOFF.md).
- Install locally with `history/tools/install-local.sh`.
