from pathlib import Path
import os, json, datetime, tempfile
import numpy as np

class RolloutTrace:
    def __init__(self, root, joints, prompt):
        root = Path(root).expanduser()
        root.mkdir(exist_ok=True, parents=True)
        self.path = Path(tempfile.mkdtemp(prefix='run-', dir=root))
        self.joints, self.prompt = list(joints), prompt
        self.chunks = []
        self.steps = []
        self.dispatches = []
        self.settings = {}
        self.images = {}
        print('PI05_TRACE', self.path, flush=True)

    def chunk(self, tick, kind, obs, actions):
        for key in (k for k,v in obs.items() if isinstance(v,np.ndarray) and v.ndim==3):
            if key in obs:
                self.images[(tick, key)] = obs[key]
        rtc = obs.get('rtc', {})
        self.chunks.append((tick, kind, obs['observation/state'].copy(),
                            rtc.get('prefix'), rtc.get('weights'), actions.copy()))
        return len(self.chunks)-1

    def step(self, tick, chunk, age, raw, target, feedback, wrist):
        self.steps.append((tick, chunk, age, raw.copy(), target.copy(), feedback.copy(), wrist.copy()))

    def dispatch(self, target):
        self.dispatches.append(target.copy())

    def save(self):
        if self.dispatches:
            np.savez_compressed(self.path/'dispatches.npz', sent_target_rad=np.asarray(self.dispatches))

        arrays = {}
        fields = ['tick','source_chunk','chunk_age','blended_action_rad','sent_target_rad',
                  'actual_joint_rad','right_wrist_world_xyz_xyzw']
        for key, values in zip(fields, zip(*self.steps)):
            arrays[key] = np.asarray(values)
        np.savez_compressed(self.path/'steps.npz', **arrays)
        for i,(tick,kind,state,prefix,weights,actions) in enumerate(self.chunks):
            data = dict(tick=tick,kind=kind,state_rad=state,actions_rad=actions)
            if prefix is not None:
                data.update(rtc_prefix_rad=prefix,rtc_weights=weights)
            np.savez_compressed(self.path/f'chunk-{i:02}.npz', **data)
        for (tick,key),img in self.images.items():
            np.savez_compressed(self.path/f'obs-{tick:03}-{key.split("/")[-1]}.npz', rgb=img)
        (self.path/'metadata.json').write_text(json.dumps(dict(joints=self.joints,prompt=self.prompt,
            chunks=len(self.chunks),steps=len(self.steps),image_keys=sorted(set(k for _,k in self.images)),
            wrist_body='/Workspace/Robot/Link7_R',wrist_frame='world, m, xyzw, post-step',
            control_hz=30, initial_chunk=0,
            warmup_chunk=next((i for i, c in enumerate(self.chunks) if c[1]=='warmup'), None),
            **self.settings), indent=2))
