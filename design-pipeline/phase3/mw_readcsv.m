function [M, names] = mw_readcsv(file)
% MW_READCSV  Numeric CSV with one header line -> matrix and column names.
fid = fopen(file, 'r');
if fid < 0, error('Cannot open %s', file); end
hdr = fgetl(fid);
names = strsplit(strtrim(hdr), ',');
C = textscan(fid, repmat('%f', 1, numel(names)), 'Delimiter', ',');
fclose(fid);
n = min(cellfun(@numel, C));
for k = 1:numel(C), C{k} = C{k}(1:n); end
M = [C{:}];
end
