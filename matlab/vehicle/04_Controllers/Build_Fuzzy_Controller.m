function controller = Build_Fuzzy_Controller(name, P, rules)
%BUILD_FUZZY_CONTROLLER Construct a project-native two-input Mamdani controller.
if nargin < 1 || isempty(name), name = 'baseline'; end
if nargin < 2 || isempty(P), P = EV_Parameters(); end
if nargin < 3 || isempty(rules)
    switch lower(char(name))
        case {'baseline','original'}
            rules = P.fuzzy.originalRules;
        case {'published_gwo','published-gwo'}
            rules = P.fuzzy.publishedGwoRules;
        otherwise
            error('Pass a 5-by-5 integer rule matrix for this controller name.');
    end
end
if ~isequal(size(rules),[5 5]) || any(rules(:) < 1) || any(rules(:) > 5) || ...
        any(rules(:) ~= round(rules(:)))
    error('Rule matrix must be 5-by-5 with integer outputs from 1 through 5.');
end
controller = struct('name',char(name),'type','fuzzy','k',NaN,'rules',rules);
end
