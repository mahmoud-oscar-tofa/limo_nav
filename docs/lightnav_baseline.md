# O6 Baseline: LightNav-0 on phone clips

## Setup
- Model: LightNav-0, pretrained (no fine-tuning). Colab, Tesla T4.
- Precision: float16 (T4 has no bfloat16 support).
- Install: `lightorigins/LightNav-0` (the `lightrobo` URL from the issue was not used).
- Aspect mode: `keep`. Camera: phone, landscape (not the LIMO camera).
- Instruction: `Go to the <object> in front and stop.`
- Server recording: 8/8 episodes rendered to mp4.

## Results

| Clip | Object | Output | Forward per step (m) | Yaw (rad) | Stop |
|---|---|---|---|---|---|
| clip01_bottle | bottle | A | ~0 | −0.16 to −0.28 (right) | no |
| clip02_bottle | bottle | A | ~0 | −0.16 to −0.28 (right) | no |
| clip01_chair | chair | A | ~0 | −0.16 to −0.28 (right) | no |
| clip02_chair | chair | D | ~0 | +0.15 to +0.27 (left) | no |
| clip01_laptop | laptop | B | 0 | 0 | check `stop` flag |
| clip02_laptop | laptop | B | 0 | 0 | check `stop` flag |
| clip01_backpack | backpack | B | 0 | 0 | check `stop` flag |
| clip03_bottle | bottle | B | 0 | 0 | duplicate, remove |

Output groups:
- **A:** same action tokens for three clips, turns right, no forward motion.
- **B:** zero waypoints from the first step for all three laptop and backpack clips.
- **D:** turns left, no forward motion.
- **Black video (sanity check):** forward ~0.15 m per step, so the model does react to the input.

## Object choice
The model output contains no object label, so the correct-object column can only be judged from the rendered videos. Status: pending.

## Open points
1. Cause not confirmed: model behaviour or input pipeline.
2. Only 3 distinct outputs across 8 clips and 4 objects; the output barely depends on the image.
3. Velocity sign: `linear_velocity` is negative while forward waypoints are positive.
4. No cup clip yet (required for all 5 objects).
5. Match each server episode to its clip before using the renders as evidence.
