function [summaryTable, stats, runData, cfg] = export_MC_table(options)
%EXPORT_MC_TABLE Export selected MC trials, with per-metric populations.
% Run this function from MATLAB; no simulations or result MAT files are changed.
% Edit the explicit CONFIGURATION below, or pass a scalar options struct:
%   export_MC_table
%   export_MC_table(struct('mcRuns',1:100))
%   export_MC_table(struct('mcRuns',[51 53 55]))
% MC ordinals 51:100 mean case IDs 251:300 (sigma 2), 451:500 (sigma 4).
% The indexBaseMultiplier stays 100, regardless of how many runs you select.
%
% Workbook: Summary (display), Stats (numeric estimates/SD/N/rank),
% RunData (numeric per-run values and file provenance), Settings.
% Output arrays follow the environment, noise, method, and metric list order.

%% ================= CONFIGURATION: edit here =================
codeDir = fileparts(mfilename('fullpath'));

% {environment ID, display name}; delete/reorder rows to select environments.
cfg.environments = {44, 'Cor'; 34, 'RC'; 53, 'NUF'};
% {sigma preset ID, noise label, standard deviation}.
cfg.noiseCases = {2, '(i)', 0.01; 4, '(ii)', 0.03};

% {display name, saved filename stem, explore flag, state variable}.
% Original util uses log-det; utiltr is a different sensitivity variant.
cfg.methods = { ...
    'RIEKF-tr',   'RIEKF_active',     0, 'X'; ...
    'RIEKF-det',  'RIEKF_active_det', 0, 'X'; ...
    'RIEKF-util', 'RIEKF_util',       1, 'X'; ...
    'RIEKF-s&l',  'RIEKFc',           1, 'X'; ...
    'RIEKF-glb',  'RIEKF_active',     1, 'X'; ...
    'EKF-tr',     'EKF_active',       0, 'x'; ...
    'EKF-util',   'EKF_util',         1, 'x'; ...
    'EKF-glb',    'EKF_active',       1, 'x'};

cfg.mcRuns = 1:100;            % e.g. 1:50, 51:100, 1:100, [1 3 5]
cfg.indexBaseMultiplier = 100;  % DO NOT change this to your selected run count.
% Optional absolute indices, one cell per noiseCases row; overrides mcRuns.
cfg.caseIndicesPerNoise = {};   % e.g. {251:300, 451:500}
cfg.op = 2;
cfg.resultRoot = codeDir;       % contains env/, 2result/, 4result/, ...
cfg.resultTag = '';             % e.g. '_cam90' reads 2result_cam90/
cfg.maxSteps = 1000;
cfg.completionThreshold = 0.95;

% {} = feature intersection across ALL selected methods, per MC trial,
% BEFORE success filtering. Filtering/reordering MC trials does not change
% that trial's feature set, but changing the reference METHODS can change it.
% You can explicitly fix a subset of the SELECTED method labels, e.g.:
% cfg.commonMapMethods = {'RIEKF-tr','RIEKF-util','RIEKF-glb'};
% A method missing any reference feature gets n.a., not a smaller map set.
cfg.commonMapMethods = {};
cfg.stepsMetric = 'saved_i';     % Table 3: saved i; alternative 'executed'.
cfg.excludeFirstPlanningTime = false; % Table 3: mean of all recorded timers.
cfg.missingPolicy = 'error';     % 'error', or 'paired' drops entire MC trial.

% METRICS: delete/reorder rows, or change Enabled to false.
% {Enabled, UniqueKey, Header, SourceField, Population, Aggregation, Decimals, Rank}
% Population: 'all' or each method's OWN 'success' runs (not common success).
% Aggregation: 'meanstd' (sample SD), 'count' (sum of binary Success).
% Rank: 'higher', 'lower', 'one' (distance from 1), or 'none'.
% Rank is descriptive, uses displayed precision, and does not test significance.
% It is exported numerically in Stats; the workbook has no red/blue formatting.
cfg.metrics = { ...
 true, 'Succ',           'Succ.',                       'Success',          'all',     'count',   0, 'higher'; ...
 true, 'ObsFeat_all',    'Obs. feat. [all]',             'ObservedFeatures', 'all',     'meanstd', 1, 'higher'; ...
 true, 'Cov_all',        'Cov. (%) [all]',               'Cov_pct',          'all',     'meanstd', 1, 'higher'; ...
 true, 'RMSE_R_success', 'RMSE_R (10^-2 rad) [success]', 'RMSE_R_1e2rad',    'success', 'meanstd', 2, 'lower'; ...
 true, 'RMSE_x_success', 'RMSE_x (cm) [success]',        'RMSE_x_cm',        'success', 'meanstd', 1, 'lower'; ...
 true, 'e_map_success',  'e_map (cm) [success]',         'e_map_cm',         'success', 'meanstd', 1, 'lower'; ...
 true, 'NEES_success',   'NEES_pose [success]',          'NEES_pose',        'success', 'meanstd', 2, 'one'; ...
 true, 'Steps_success',  'Steps [success]',              'Steps',            'success', 'meanstd', 0, 'lower'; ...
 true, 'L_success',      'L (m) [success]',              'L_m',              'success', 'meanstd', 0, 'lower'; ...
 true, 'T_plan_all',     'T_plan (ms) [all]',            'T_plan_ms',        'all',     'meanstd', 1, 'lower'; ...
 ... % Additional ALL-run errors, appended after the Table 3 columns:
 true, 'RMSE_R_all',     'RMSE_R (10^-2 rad) [all]',     'RMSE_R_1e2rad',    'all',     'meanstd', 2, 'lower'; ...
 true, 'RMSE_x_all',     'RMSE_x (cm) [all]',            'RMSE_x_cm',        'all',     'meanstd', 1, 'lower'; ...
 true, 'e_map_all',      'e_map (cm) [all]',             'e_map_cm',         'all',     'meanstd', 1, 'lower'; ...
 true, 'NEES_all',       'NEES_pose [all]',              'NEES_pose',        'all',     'meanstd', 2, 'one'};

% Empty -> MC_table_MC51-100.xlsx, or an appropriate selection-based name.
cfg.outputFile = '';
cfg.overwrite = true;           % only replaces the generated workbook.
cfg.writeRunData = true;
cfg.writeWorkbook = true;       % false returns arrays only (useful for checks).
%% ================= END CONFIGURATION =================

if nargin<1, options=struct(); end
assert(isstruct(options)&&isscalar(options),'export_MC_table:options','options must be a scalar struct.');
for f=fieldnames(options)'
    assert(isfield(cfg,f{1}),'export_MC_table:option','Unknown option: %s',f{1});
    cfg.(f{1})=options.(f{1});
end
validateConfig(cfg);
labels=cfg.methods(:,1)'; nM=numel(labels);
if isempty(cfg.commonMapMethods), cfg.commonMapMethods=labels; end
[known,reference]=ismember(cfg.commonMapMethods,labels);
assert(all(known)&&numel(unique(reference))==numel(reference)&&~isempty(reference), ...
    'export_MC_table:reference','commonMapMethods must be distinct selected method labels.');
metric=cfg.metrics(cell2mat(cfg.metrics(:,1)),:);
if isempty(cfg.outputFile)
    if isempty(cfg.caseIndicesPerNoise), tag=selectionTag(cfg.mcRuns); else, tag='absolute_indices'; end
    cfg.outputFile=fullfile(codeDir,['MC_table_' tag '.xlsx']);
end
rawNames={'Env','EnvID','Noise','SigmaID','Sigma','MCRun','CaseIndex','Method', ...
    'FileStem','Explore','FileExists','PairedFilesComplete','Success', ...
    'ObservedFeatures','Cov_pct','RMSE_R_1e2rad','RMSE_x_cm','e_map_cm','NEES_pose', ...
    'Steps','L_m','T_plan_ms','SavedLoopIndex','ExecutedControls','CommonFeatures', ...
    'EndReason','SourceFile','SourceBytes','SourceModified'};
rawRows=cell(0,numel(rawNames));
for ie=1:size(cfg.environments,1)
    envId=cfg.environments{ie,1}; envName=cfg.environments{ie,2};
    F=load(fullfile(cfg.resultRoot,'env',sprintf('envVoxel%d.mat',envId)),'feature');
    assert(isfield(F,'feature')&&size(F.feature,1)==3,'export_MC_table:features','Invalid ground-truth features.');
    for is=1:size(cfg.noiseCases,1)
        sigmaId=cfg.noiseCases{is,1}; noise=cfg.noiseCases{is,2}; sigma=cfg.noiseCases{is,3};
        if isempty(cfg.caseIndicesPerNoise)
            ordinals=cfg.mcRuns(:)'; caseIds=sigmaId*cfg.indexBaseMultiplier+ordinals;
        else
            caseIds=cfg.caseIndicesPerNoise{is}(:)'; ordinals=caseIds-sigmaId*cfg.indexBaseMultiplier;
        end
        files=cell(numel(caseIds),nM); present=false(size(files));
        for r=1:numel(caseIds)
            for k=1:nM
                files{r,k}=fullfile(cfg.resultRoot,sprintf('%dresult%s',sigmaId,cfg.resultTag), ...
                    sprintf('%d%s%d%d%d.mat',caseIds(r),cfg.methods{k,2},cfg.op,cfg.methods{k,3},envId));
                present(r,k)=isfile(files{r,k});
            end
        end
        paired=all(present,2);
        if any(~present(:))
            first=find(~present,1);
            assert(~strcmp(cfg.missingPolicy,'error'),'export_MC_table:missing', ...
                'Missing result: %s. No workbook was replaced.',files{first});
            warning('export_MC_table:paired','env=%d noise=%d: excluding %d incomplete MC trials from all methods.',envId,sigmaId,nnz(~paired));
        end
        for r=1:numel(caseIds)
            A=cell(nM,1); common=[];
            if paired(r)
                for k=1:nM, A{k}=readRun(files{r,k},cfg.methods{k,4}); end
                common=A{reference(1)}.vis_feat(:)';
                for k=reference(2:end), common=intersect(common,A{k}.vis_feat(:)'); end
            end
            for k=1:nM
                v=nan(1,13); reason='missing paired file'; bytes=NaN; modified='';
                if paired(r)
                    a=A{k}; t=a.t(:);
                    if cfg.excludeFirstPlanningTime&&~isempty(t), t=t(2:end); end
                    nees=NaN;
                    if isfield(a,'NEES_pose')
                        valid=a.NEES_pose(isfinite(a.NEES_pose));
                        if ~isempty(valid), nees=mean(valid); end
                    end
                    steps=a.i; if strcmp(cfg.stepsMetric,'executed'), steps=size(a.u,2); end
                    success=strcmp(char(a.endReason),'noFrontier')&&a.i<=cfg.maxSteps&&a.explCov>=cfg.completionThreshold;
                    v=[success,numel(a.vis_feat),100*a.explCov,100*a.rmse_o,100*a.rmse_p, ...
                        mapError(a,common,F.feature),nees,steps,sum(vecnorm(a.u(4:6,:),2,1)), ...
                        1000*mean(t,'omitnan'),a.i,size(a.u,2),numel(common)];
                    assert(all(isfinite(v([1:5 8:9 11:13]))),'export_MC_table:values','Invalid core values: %s',files{r,k});
                    reason=char(a.endReason);
                end
                if present(r,k)
                    info=dir(files{r,k}); bytes=info.bytes; modified=datestr(info.datenum,31);
                end
                rawRows(end+1,:)=[{envName,envId,noise,sigmaId,sigma,ordinals(r),caseIds(r),labels{k}, ...
                    cfg.methods{k,2},cfg.methods{k,3},present(r,k),paired(r)},num2cell(v), ...
                    {reason,files{r,k},bytes,modified}]; %#ok<AGROW>
            end
        end
        fprintf('Read env=%d (%s), noise=%d: %d/%d paired MC trials, %d methods.\n', ...
            envId,envName,sigmaId,nnz(paired),numel(caseIds),nM);
    end
end
runData=cell2table(rawRows,'VariableNames',rawNames);

paperRows={}; statRows={};
for ie=1:size(cfg.environments,1)
    for is=1:size(cfg.noiseCases,1)
        envId=cfg.environments{ie,1}; sigmaId=cfg.noiseCases{is,1};
        envName=cfg.environments{ie,2}; noise=cfg.noiseCases{is,2};
        ix=runData.EnvID==envId & runData.SigmaID==sigmaId;
        display=cell(nM,size(metric,1)); estimates=nan(nM,size(metric,1)); blockStats=cell(nM,size(metric,1));
        for k=1:nM
            rows=runData(ix & strcmp(runData.Method,labels{k}),:);
            available=rows.PairedFilesComplete;
            for j=1:size(metric,1)
                sourceField=metric{j,4}; subset=metric{j,5}; agg=metric{j,6}; d=metric{j,7};
                use=available; if strcmp(subset,'success'), use=use & rows.Success==1; end
                values=rows.(sourceField)(use);
                [estimate,sd,txt,nValid]=summarize(values,agg,d);
                display{k,j}=txt; estimates(k,j)=estimate;
                blockStats{k,j}={envName,envId,noise,sigmaId,labels{k},metric{j,2},metric{j,3}, ...
                    sourceField,subset,agg,numel(available),nnz(available),nnz(available & rows.Success==1), ...
                    numel(values),nValid,estimate,sd,NaN};
            end
        end
        for j=1:size(metric,1)
            rank=displayRanks(estimates(:,j),metric{j,7},metric{j,8});
            for k=1:nM, blockStats{k,j}{end}=rank(k); end
        end
        for k=1:nM
            paperRows(end+1,:)=[{envName,noise,labels{k}},display(k,:)]; %#ok<AGROW>
            for j=1:size(metric,1), statRows(end+1,:)=blockStats{k,j}; end %#ok<AGROW>
        end
    end
end
summaryTable=[{'Env.','Noise','Method'},metric(:,3)';paperRows];
stats=cell2table(statRows,'VariableNames',{'Env','EnvID','Noise','SigmaID','Method','MetricKey', ...
    'MetricHeader','SourceField','Population','Aggregation','RequestedRuns','AvailableRuns', ...
    'SuccessfulRuns','N','NValid','Estimate','SD','DisplayRank'});
if any(stats.NValid<stats.N)
    warning('export_MC_table:unavailable','Some metrics contain unavailable values; their summaries are n.a. Check Stats N/NValid.');
end
if cfg.writeWorkbook
    saveWorkbook(summaryTable,stats,runData,cfg);
    fprintf('Exported %d summary rows to %s\n',size(paperRows,1),cfg.outputFile);
end
end

function a=readRun(file,xf)
a=load(file,xf,'vis_feat','rmse_o','rmse_p','NEES_pose','explCov','endReason','i','u','t');
assert(all(isfield(a,{xf,'vis_feat','rmse_o','rmse_p','explCov','endReason','i','u','t'})), ...
    'export_MC_table:fields','Missing required field: %s',file);
a.state=a.(xf);
assert(size(a.state,1)==3&&size(a.state,2)==4+numel(a.vis_feat)&&size(a.u,1)==6, ...
    'export_MC_table:dimensions','Invalid state/control dimensions: %s',file);
assert(numel(unique(a.vis_feat))==numel(a.vis_feat),'export_MC_table:features','Duplicate feature IDs: %s',file);
assert(isscalar(a.i)&&a.i>=1&&size(a.u,2)<=a.i-1&&isscalar(a.explCov)&&a.explCov>=0&&a.explCov<=1, ...
    'export_MC_table:values','Invalid step count or coverage: %s',file);
end

function e=mapError(a,common,features)
e=NaN; if isempty(common), return; end
assert(all(common>=1&common==fix(common)&common<=size(features,2)), ...
    'export_MC_table:features','Feature ID outside ground truth array.');
[found,idx]=ismember(common,a.vis_feat(:)'); if ~all(found), return; end
e=100*sqrt(mean(sum((a.state(:,4+idx)-features(:,common)).^2,1)));
end

function [estimate,sd,txt,nValid]=summarize(v,agg,d)
nValid=nnz(isfinite(v)); estimate=NaN; sd=NaN; txt='n.a.';
if isempty(v)||nValid<numel(v), return; end % Never silently omit missing map/NEES values.
if strcmp(agg,'count')
    estimate=sum(v); txt=sprintf('%.*f',d,estimate);
else
    estimate=mean(v);
    if numel(v)==1, txt=sprintf('%.*f (n=1)',d,estimate); return; end
    sd=std(v,0); txt=sprintf('%.*f %s %.*f',d,estimate,char(177),d,sd);
end
end

function rank=displayRanks(v,d,direction)
rank=nan(size(v)); if strcmp(direction,'none'), return; end
valid=isfinite(v); z=round(v(valid),d);
if strcmp(direction,'higher'), z=-z; elseif strcmp(direction,'one'), z=round(abs(z-1),d); end
[~,~,r]=unique(z,'sorted'); rank(valid)=r;
end

function saveWorkbook(summary,stats,runs,c)
folder=fileparts(c.outputFile); if isempty(folder), folder=pwd; end
assert(isfolder(folder),'export_MC_table:outputDir','Output directory does not exist: %s',folder);
assert(c.overwrite||~isfile(c.outputFile),'export_MC_table:exists','Output exists and overwrite=false: %s',c.outputFile);
[~,~,ext]=fileparts(c.outputFile); assert(strcmpi(ext,'.xlsx'),'export_MC_table:extension','outputFile must end in .xlsx.');
temp=[tempname(folder) '.xlsx']; cleanup=onCleanup(@() removeTemp(temp)); %#ok<NASGU>
writecell(summary,temp,'Sheet','Summary','UseExcel',false,'AutoFitWidth',true);
writetable(stats,temp,'Sheet','Stats','UseExcel',false,'AutoFitWidth',true);
if c.writeRunData, writetable(runs,temp,'Sheet','RunData','UseExcel',false,'AutoFitWidth',true); end
notes={'Setting','Value';'Generated',datestr(now,31);'Result root',c.resultRoot; ...
    'Result suffix',c.resultTag;'MC ordinals',mat2str(c.mcRuns); ...
    'Absolute index override',indicesText(c.caseIndicesPerNoise); ...
    'Index base multiplier',c.indexBaseMultiplier;'Method order',strjoin(c.methods(:,1)',', '); ...
    'Environments',strjoin(c.environments(:,2)',', ');'Noise IDs',mat2str([c.noiseCases{:,1}]); ...
    'Success',sprintf('noFrontier, i <= %d, coverage >= %.4g',c.maxSteps,c.completionThreshold); ...
    'Map reference methods',strjoin(c.commonMapMethods,', '); ...
    'Map error','Common mapped features per MC trial BEFORE success filtering; changing reference methods changes the metric'; ...
    'Success population','Each method own successful runs; not the intersection of successful trials'; ...
    'All population','All available paired trials among requested MC ordinals'; ...
    'Steps',c.stepsMetric;'Planning time','Mean recorded timers per run in ms, including map/planning/evaluation bookkeeping'; ...
    'Exclude first timer',c.excludeFirstPlanningTime;'NEES','Saved pose NEES already divided by six; mean over finite time samples per run'; ...
    'SD','Sample standard deviation of per-run values; n=1 has unavailable SD'; ...
    'Missing policy',c.missingPolicy;'Unavailable metrics','n.a.; N and NValid differ in Stats; missing numeric values are blank, not zero'; ...
    'Display rank','Distinct rounded estimates; NEES ranked by distance to one; not statistical significance'; ...
    'Source version','Reads current MAT files, not cached paper CSVs; file timestamps/bytes recorded in RunData'};
writecell(notes,temp,'Sheet','Settings','Range','A1','UseExcel',false,'AutoFitWidth',true);
writecell([{'Enabled','Key','Header','SourceField','Population','Aggregation','Decimals','Rank'};c.metrics], ...
    temp,'Sheet','Settings','Range','A28','UseExcel',false,'AutoFitWidth',true);
[ok,msg]=movefile(temp,c.outputFile,'f');
assert(ok,'export_MC_table:save','Cannot replace output (is it open in Excel?): %s',msg);
end

function removeTemp(f)
if isfile(f), delete(f); end
end

function s=indicesText(c)
if isempty(c), s='automatic from mcRuns'; else, s=strjoin(cellfun(@mat2str,c,'UniformOutput',false),'; '); end
end

function tag=selectionTag(v)
v=v(:)';
if numel(v)==1, tag=sprintf('MC%d',v);
elseif all(diff(v)==1), tag=sprintf('MC%d-%d',v(1),v(end));
else, tag=['MC' strjoin(arrayfun(@num2str,v,'UniformOutput',false),'-')]; end
if numel(tag)>120, tag=sprintf('MC_custom_%druns',numel(v)); end
end

function validateConfig(c)
assert(iscell(c.environments)&&size(c.environments,2)==2&&~isempty(c.environments), ...
    'export_MC_table:environments','environments must have {ID,label} rows.');
assert(numel(unique([c.environments{:,1}]))==size(c.environments,1),'export_MC_table:environments','Duplicate environment IDs.');
assert(iscell(c.noiseCases)&&size(c.noiseCases,2)==3&&~isempty(c.noiseCases), ...
    'export_MC_table:noiseCases','noiseCases must have {ID,label,sigma} rows.');
assert(numel(unique([c.noiseCases{:,1}]))==size(c.noiseCases,1),'export_MC_table:noiseCases','Duplicate noise IDs.');
assert(iscell(c.methods)&&size(c.methods,2)==4&&~isempty(c.methods), ...
    'export_MC_table:methods','methods must have {label,stem,explore,stateVariable} rows.');
assert(numel(unique(c.methods(:,1)))==size(c.methods,1),'export_MC_table:methods','Duplicate method labels.');
assert(all(ismember(c.methods(:,4),{'X','x'})),'export_MC_table:methods','State variable must be X or x.');
assert(isnumeric(c.mcRuns)&&isvector(c.mcRuns)&&~isempty(c.mcRuns)&&all(isfinite(c.mcRuns)) ...
    &&all(c.mcRuns>=1&c.mcRuns==fix(c.mcRuns))&&numel(unique(c.mcRuns))==numel(c.mcRuns), ...
    'export_MC_table:mcRuns','mcRuns must contain distinct positive integer ordinals.');
assert(isscalar(c.indexBaseMultiplier)&&isfinite(c.indexBaseMultiplier)&&c.indexBaseMultiplier>=1 ...
    &&c.indexBaseMultiplier==fix(c.indexBaseMultiplier),'export_MC_table:indices','Invalid indexBaseMultiplier.');
if ~isempty(c.caseIndicesPerNoise)
    assert(iscell(c.caseIndicesPerNoise)&&numel(c.caseIndicesPerNoise)==size(c.noiseCases,1), ...
        'export_MC_table:indices','Provide one absolute index vector per noise case.');
    for j=1:numel(c.caseIndicesPerNoise)
        v=c.caseIndicesPerNoise{j};
        assert(isnumeric(v)&&isvector(v)&&~isempty(v)&&all(isfinite(v))&&all(v>=1&v==fix(v)) ...
            &&numel(unique(v))==numel(v),'export_MC_table:indices','Invalid absolute index vector.');
    end
end
assert(ismember(c.missingPolicy,{'error','paired'})&&ismember(c.stepsMetric,{'saved_i','executed'}), ...
    'export_MC_table:choice','Invalid missingPolicy or stepsMetric.');
assert(isscalar(c.maxSteps)&&isfinite(c.maxSteps)&&c.maxSteps>=1&&c.maxSteps==fix(c.maxSteps) ...
    &&isscalar(c.completionThreshold)&&isfinite(c.completionThreshold)&&c.completionThreshold>=0&&c.completionThreshold<=1, ...
    'export_MC_table:success','Invalid success criteria.');
sources={'Success','ObservedFeatures','Cov_pct','RMSE_R_1e2rad','RMSE_x_cm','e_map_cm', ...
    'NEES_pose','Steps','L_m','T_plan_ms','SavedLoopIndex','ExecutedControls','CommonFeatures'};
assert(iscell(c.metrics)&&size(c.metrics,2)==8&&~isempty(c.metrics),'export_MC_table:metrics','metrics must have eight columns.');
assert(all(cellfun(@(x) (islogical(x)||isnumeric(x))&&isscalar(x)&&ismember(x,[0 1]),c.metrics(:,1))), ...
    'export_MC_table:metrics','Enabled must be true or false.');
assert(numel(unique(c.metrics(:,2)))==size(c.metrics,1),'export_MC_table:metrics','Metric keys must be unique.');
assert(any(cell2mat(c.metrics(:,1))),'export_MC_table:metrics','Enable at least one metric.');
for j=1:size(c.metrics,1)
    m=c.metrics(j,:);
    assert(ischar(m{2})&&isvarname(m{2})&&ischar(m{3})&&ismember(m{4},sources) ...
        &&ismember(m{5},{'all','success'})&&ismember(m{6},{'meanstd','count'}) ...
        &&isscalar(m{7})&&isnumeric(m{7})&&isfinite(m{7})&&m{7}>=0&&m{7}==fix(m{7}) ...
        &&ismember(m{8},{'higher','lower','one','none'}),'export_MC_table:metrics','Invalid metric row %d.',j);
    assert(~strcmp(m{6},'count')||strcmp(m{4},'Success'), ...
        'export_MC_table:metrics','count is reserved for the binary Success source.');
end
end
