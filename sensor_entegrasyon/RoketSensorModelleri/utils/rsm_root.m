function r = rsm_root()
%RSM_ROOT Proje kök klasörünün tam yolu.
r = fileparts(fileparts(mfilename('fullpath')));
end
