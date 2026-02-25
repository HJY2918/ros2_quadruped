function Aw = slice_by_time(A, t, t_win)
% 按 [t_start, t_end] 裁剪所有字段
idx = (t >= t_win(1)) & (t <= t_win(2));
Aw = A;
Aw.t = t(idx);

f = fieldnames(A);
for k = 1:numel(f)
    name = f{k};
    if isnumeric(A.(name)) && size(A.(name),1) == numel(t)
        Aw.(name) = A.(name)(idx,:);
    end
end
end