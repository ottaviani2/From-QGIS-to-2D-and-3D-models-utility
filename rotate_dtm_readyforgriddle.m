function [angle_to_y] = rotate_dtm_rfg(georaster, stl_out, rotate, z_deep, z_cutoff, georaster_out, EPGS, gridStep, max_edge_length)

    %georaster = "C:\Users\fraot\Documents\Dottorato\UPGRADE\Case_Studies\ARPA_Lombardia\3D_Model\Grosotto\Grosotto_DTM_2.tif";
    %stl_out = 'Masuccio.stl';
    %z_cutoff = 3600;
    %z_deep = 500;
    %rotate = true;
    %georaster_out =
    %"C:\Users\fraot\Documents\Dottorato\UPGRADE\Case_Studies\ARPA_Lombardia\3D_Model\Grosotto\Grosotto_DTM_Filled_NoData.tif";
    %EPGS = 32632;
    %gridStep = 2;
    %max_edge_length = 5;
    
    % Return the angle to Y axis in radiant

    [A,R] = readgeoraster(georaster,"OutputType","double");
    
    %% GEOGRAPHIC COORDINATES
    x_step = (R.XWorldLimits(2)-R.XWorldLimits(1))./(R.RasterSize(2)-1);
    y_step = (R.YWorldLimits(2)-R.YWorldLimits(1))./(R.RasterSize(1)-1);
    x_R = R.XWorldLimits(1)+1./2*x_step:x_step:R.XWorldLimits(2)+1./2*x_step;
    y_R = R.YWorldLimits(1)+1./2*y_step:y_step:R.YWorldLimits(2)+1./2*y_step;
    
    %%
    Y_R = zeros(1,R.RasterSize(1).*R.RasterSize(2));
    X_R = zeros(1,R.RasterSize(1).*R.RasterSize(2));
    HEIGHT = zeros(1,R.RasterSize(1).*R.RasterSize(2));
    h = zeros(R.RasterSize(1),R.RasterSize(2));
    
    n = 1;
    for i = 1:R.RasterSize(1)
        for j = 1:R.RasterSize(2)
            Y_R(n)=y_R(i);
            X_R(n)=x_R(j);
            if A(i,j)<=0
                h(i,j)=-1;
                HEIGHT(n) = -1;
            else
                h(i,j)=A(i,j);
                HEIGHT(n) = A(i,j);
            end
            n=n+1;
        end
    end
    
    %%
    % Create the point cloud
    ptCloud = pointCloud([X_R',flipud(Y_R'), HEIGHT']);
    
    %%
    % Create a logical index for values not equal to -9999
    validIndices = HEIGHT >= 0;
    
    % Filter the point cloud
    filteredPtCloud = pointCloud(ptCloud.Location(validIndices, :));

    % %select ground point, clean noise, remove invalid points
    % groundPtsIdx = segmentGroundSMRF(filteredPtCloud);
    % ptCloudWithGround = select(filteredPtCloud,groundPtsIdx);
    % ptCloudWithGround_Out = pcdenoise(ptCloudWithGround);
    % ptCloudWithGround_Out = removeInvalidPoints(ptCloudWithGround_Out);
    % 
    %downsample
    filteredPtCloud = pcdownsample(filteredPtCloud,'gridAverage',gridStep);

    figure
    pcshow(filteredPtCloud);
    title('DTM');
    xlabel('X-axis');
    ylabel('Y-axis');
    zlabel('Z-axis');
    
    
    %%
    %procedure for create .stl file
    x = filteredPtCloud.Location(:,1);
    y = filteredPtCloud.Location(:,2);
    z = filteredPtCloud.Location(:,3);

    %% THIS PART ROTATE THE PC MATCHING THE Y AXIS
    if rotate
        % Find point with min X and point with max Y
        [~, idx_min_x] = min(x);
        [~, idx_max_y] = max(y);
        
        P1 = [x(idx_min_x), y(idx_min_x)];  % Point with min X
        P2 = [x(idx_max_y), y(idx_max_y)];  % Point with max Y
        
        % Define direction vector from P1 to P2
        direction = P2 - P1;
        
        % Compute angle between direction and Y-axis (0,1)
        angle_to_y = atan2(direction(1), direction(2));  % x then y
        
        % Rotate all points around P1
        x_shifted = x - P1(1);
        y_shifted = y - P1(2);
        
        % Rotation matrix (rotate so direction aligns with Y-axis)
        R_m = [cos(angle_to_y), -sin(angle_to_y);
             sin(angle_to_y),  cos(angle_to_y)];
        
        rotated_xy = R_m * [x_shifted'; y_shifted'];
        
        x_rot = rotated_xy(1,:)' +-P1(1);  % shift back if needed
        y_rot = rotated_xy(2,:)' + P1(2);
        
        % Create rotated point cloud
        rotatedPtCloud = pointCloud([x_rot, y_rot, z]);
        
        % Plot for visual confirmation
        figure;
        subplot(1,2,1);
        scatter(x, y, 1, z); axis equal; title('Original'); colorbar;
        
        subplot(1,2,2);
        scatter(x_rot, y_rot, 1, z); axis equal; title('Rotated to Align with Y-axis'); colorbar;
        
        
        %%
        pcshow(rotatedPtCloud);
        
        x = rotatedPtCloud.Location(:,1);
        y = rotatedPtCloud.Location(:,2);
        z = rotatedPtCloud.Location(:,3);
    end
    
    %%
    if nargin < 4
        z_deep = 500;
    end
    if nargin < 5
        z_cutoff = max(z);
    end
    
    % 2D triangulation in XY
    dt = delaunayTriangulation(x, y);
    
    % Set your maximum edge length
    %max_edge_length = 5; % Adjust this value as needed
    
    % Identify vertices to keep (below cutoff)
    valid_idx = z <= z_cutoff;
    
    % Filter vertices
    x_filtered = x(valid_idx);
    y_filtered = y(valid_idx);
    z_filtered = z(valid_idx);
    
    % Re-triangulate with filtered points
    dt_filtered = delaunayTriangulation(x_filtered, y_filtered);
    T_filtered = dt_filtered.ConnectivityList;
    
    % Filter triangles by edge length
    num_triangles = size(T_filtered, 1);
    valid_triangles = true(num_triangles, 1);
    
    for i = 1:num_triangles
        % Get vertices of this triangle
        v1 = [x_filtered(T_filtered(i,1)), y_filtered(T_filtered(i,1))];
        v2 = [x_filtered(T_filtered(i,2)), y_filtered(T_filtered(i,2))];
        v3 = [x_filtered(T_filtered(i,3)), y_filtered(T_filtered(i,3))];
        
        % Calculate edge lengths
        edge1 = norm(v2 - v1);
        edge2 = norm(v3 - v2);
        edge3 = norm(v1 - v3);
        
        % Check if any edge exceeds the limit
        if max([edge1, edge2, edge3]) > max_edge_length
            valid_triangles(i) = false;
        end
    end
    
    % Keep only valid triangles
    T_filtered = T_filtered(valid_triangles, :);
    
    % Create top surface with actual topography
    vertices_top = [x_filtered, y_filtered, z_filtered];
    
    % Flat bottom surface
    z_flat = min(z_filtered) - z_deep; % or fixed value
    vertices_bottom = [x_filtered, y_filtered, z_flat * ones(size(z_filtered))];
    
    % Combine all vertices
    vertices_all = [vertices_top; vertices_bottom];
    n = size(x_filtered, 1); % Number of vertices per surface
    
    % Create bottom faces (reverse to orient normals downward)
    faces_bottom = fliplr(T_filtered + n); % Shift index and flip normals
    
    % Side walls - need to recompute boundary from filtered triangulation
    % Create a new triangulation object with filtered faces to get correct boundary
    dt_filtered_faces = triangulation(T_filtered, x_filtered, y_filtered);
    boundary_edges = freeBoundary(dt_filtered_faces);
    
    num_edges = size(boundary_edges, 1);
    faces_side = zeros(2 * num_edges, 3); % Two triangles per edge
    
    for i = 1:num_edges
        v1 = boundary_edges(i, 1);
        v2 = boundary_edges(i, 2);
        v1b = v1 + n; % Bottom vertex
        v2b = v2 + n;
        
        % First triangle
        faces_side(2*i - 1, :) = [v1, v1b, v2b];
        % Second triangle
        faces_side(2*i, :) = [v1, v2b, v2];
    end
    
    % Combine all faces
    faces_all = [T_filtered; faces_bottom; faces_side];
    
    % Create final triangulation object
    TR = triangulation(faces_all, vertices_all);
    
    % Export to STL (if needed)
    stlwrite(TR, stl_out);
    
    % Visualize the result
    figure
    trisurf(TR, 'FaceColor', [0.8 0.8 1], 'EdgeColor', 'k');
    axis equal
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title('Solid Mesh with Edge Length Limit');
    view(3);
    
    %%
    if nargin > 5
        geotiffwrite(georaster_out,h,R, 'CoordRefSysCode', EPGS);
    end

end
