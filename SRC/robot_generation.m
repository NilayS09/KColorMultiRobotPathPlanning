function robot_shape = robot_generation(shape,robot_radius)
    robot_shape  = [];
    i = 1;
    if(shape(1))
        sl = -robot_radius*0.707;
        el = robot_radius*0.707;
        sz = 4;
        x_side = linspace(sl,el,sz)';
        y_side = linspace(sl,el,sz)';
        square = [repelem(sl,sz,1) y_side;
                  x_side repelem(el,sz,1);
                  repelem(el,sz,1) flip(y_side);
                  flip(x_side) repelem(sl,sz,1)];
        rotate = unifrnd(0,2*pi);
        square = square*R(rotate);
        robot_shape(1).shape = square;
        i = i+1;
    end
    if(shape(2))
        sz = 10;
        n   = linspace(0,2*pi,sz);
        circle = robot_radius*([cos(n);sin(n)]');
        robot_shape(i).shape = circle;
        i = i+1;
    end
    if(shape(3))
        sz = 4;
        sl = -robot_radius*1.732;
        el = robot_radius*1.732;
        x_side_left = linspace(sl,(el-(el-sl)/2),sz)';
        x_side_right = linspace((el-(el-sl)/2),el,sz)';
        x_side = linspace(sl,el,sz)';
        y_side = linspace(sl,el,sz)';
        triangle = [x_side_left y_side;
                    x_side_right flip(y_side);
                    flip(x_side) repelem(sl,sz,1)];
        rotate = unifrnd(0,2*pi);
        triangle = triangle*R(rotate);
        robot_shape(i).shape = triangle;
    end
end

function rot = R(phi)
 rot = [cos(phi)  sin(phi);
       -sin(phi)  cos(phi)];
end