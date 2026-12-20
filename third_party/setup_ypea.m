function ypea_dir = setup_ypea()
% SETUP_YPEA Agrega la libreria YPEA v2.2.0 (MIT) incluida en third_party/ypea
% al path de MATLAB si aun no esta disponible.
%
% Uso:
%   setup_ypea();
%
% Referencia:
%   Mostapha Kalami Heris, YPEA: Yarpiz Evolutionary Algorithms for MATLAB,
%   version 2.2.0, 2026. https://doi.org/10.5281/zenodo.24840979

this_dir = fileparts(mfilename('fullpath'));
ypea_dir = fullfile(this_dir, 'ypea');

if exist('ypea.Problem', 'class') ~= 8
    if ~isfolder(fullfile(ypea_dir, '+ypea'))
        error('setup_ypea: No se encontro la carpeta +ypea en: %s', ypea_dir);
    end
    addpath(ypea_dir);
end

if exist('ypea.Problem', 'class') ~= 8
    error('setup_ypea: No se pudo cargar la clase ypea.Problem desde: %s', ypea_dir);
end

fprintf('YPEA v2 cargado correctamente desde: %s\n', ypea_dir);
end
