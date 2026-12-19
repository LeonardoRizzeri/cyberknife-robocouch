%% Run after main in the same workspace. No additional video rendering.
% The approach samples include the waypoint twice, once in each segment.
assert(isequal(size(Q_couch),[6 61]))
assert(isequal(size(Q_cyber),[6 62]))
assert(isequal(size(Q_couch_follow),[6 91]))
assert(isequal(size(Q_cyber_follow),size(Q_couch_follow)))
for joints = {Q_couch,Q_cyber,Q_couch_follow,Q_cyber_follow}
    assert(isreal(joints{1}) && all(isfinite(joints{1}),'all'))
end

% Check the start, both samples of the waypoint and the end of the approach.
knots = [1 31 32 62];
poses = {Ttw_ini,Ttw_via,Ttw_via,Ttw_des};
for j = 1:numel(knots)
    arm = fwdkinCyber(Q_cyber(:,knots(j)),paramsCyber);
    assert(norm(arm.Ttw-poses{j},'fro')<1e-6,'Approach pose mismatch.')
end

% Independently recover the beam endpoint from the simulated joint angles.
beamError = zeros(1,Nfollow);
rotationError = zeros(1,Nfollow);
for j = 1:Nfollow
    couchPose = fwdkinCouch(Q_couch_follow(:,j),paramsCouch);
    arm = fwdkinCyber(Q_cyber_follow(:,j),paramsCyber);
    beamTip = arm.Ttw*[0;0;distanza;1];
    target = couchPose.T6w*Ptarget6;
    beamError(j) = norm(beamTip(1:3)-target(1:3));
    expectedPose = couchPose.T6w*Tt6_des;
    rotationError(j) = norm(arm.Ttw(1:3,1:3)-expectedPose(1:3,1:3),'fro');
end
fprintf('Tracking samples: %d. Maximum beam error: %.3g mm. Rotation residual: %.3g.\n', ...
    Nfollow,max(beamError),max(rotationError))
assert(max(beamError)<1e-6 && max(rotationError)<1e-9,'Tracking mismatch.')

% Decode the actual output files, including the last frame of each clip.
clips = {'Video_Robocouch_CyberKnife.mp4','videoFollow_cyber_to_couch.mp4'};
expectedFrames = [size(Q_couch,2)+size(Q_cyber,2),Nfollow];
for j = 1:numel(clips)
    reader = VideoReader(clips{j});
    frameCount = 0;
    while hasFrame(reader)
        frame = readFrame(reader);
        assert(max(frame(:))>min(frame(:)),'Empty video frame.')
        frameCount = frameCount+1;
    end
    fprintf('%s: %d frames at %g fps.\n',clips{j},frameCount,reader.FrameRate)
    assert(frameCount==expectedFrames(j) && abs(reader.FrameRate-30)<0.01)
end
for plotName = ["Grafici_Andamento_Giunti_Couch.jpg","Grafici_Andamento_Giunti_Cyber.jpg"]
    pixels = imread(plotName);
    assert(max(pixels(:))>min(pixels(:)),'Empty joint plot.')
end
disp('Trajectory and export checks passed.')
