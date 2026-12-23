function eezy_demo(arm)
% eezy_demo  Show routine for the video.  Use:  eezy_demo(arm)
% Each row: base, lower arm, upper arm (deg), pause after the move (s)
moves = [
     0    0    0   1.0     % home
     0   -8   30   0.5     % stretch up
     0   35  -10   0.5     % reach forward
     0    0    0   0.5
   -40   10    0   0.3     % look right
    40   10    0   0.3     % look left
     0   10    0   0.5
   -30   20  -10   0.3     % go above the object (right)
   -30   40  -35   0.8     % go down
   -30   10   10   0.3     % lift
    30   10   10   0.3     % carry to the left
    30   40  -35   0.8     % put down
    30   10   10   0.5     % lift
     0    0   20   0.2     % nod "yes" three times
     0    0   -5   0.1
     0    0   20   0.1
     0    0   -5   0.1
     0    0   20   0.1
     0    0    0   0.5     % home
];
for i = 1:size(moves, 1)
    arm.go(moves(i,1), moves(i,2), moves(i,3));
    pause(moves(i,4));
end
end
