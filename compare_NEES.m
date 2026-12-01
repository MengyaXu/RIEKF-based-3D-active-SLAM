function [stats,fig,cfg] = compare_NEES(index_sigma,op,id_f,seriesStepGap,saveCompareFigures,options)
%COMPARE_NEES Read saved results only; plot normalized pose and feature NEES.
% compare_NEES                 % Cor, noise (i), MC 1:100, successful runs
% compare_NEES(4,2,53)         % NUF, noise (ii)
% compare_NEES(2,2,44,1,true,struct('mcRuns',51:100))
% options overrides the explicit configuration below.
%% CONFIGURATION
codeDir=fileparts(mfilename('fullpath'));
cfg.mcRuns=1:100;                 % MC ordinals; case IDs = 100*sigma + MC
cfg.seriesStepGap=10;            % plot every N steps; subsampling, not smoothing
cfg.population='success';        % 'success' (own successful runs) or 'all'
cfg.resultRoot=codeDir;
cfg.resultTag='';                 % reads 2result/ or 4result/
cfg.maxSteps=1000;
cfg.completionThreshold=0.95;
cfg.outputDir=fullfile(codeDir,'fig_NEES');
cfg.visible='on';
cfg.minContributors=1;           % mask points with fewer valid runs
cfg.minContributorFraction=0.5;  % 0 = full curves; 0.5 = at least 50% of selected runs
% {label, filename stem, explore flag, planner color, backend line style}
cfg.methods={ ...
 'RIEKF-tr',  'RIEKF_active',0,1,'-'; ...
 'EKF-tr',    'EKF_active',  0,1,'--'; ...
 'RIEKF-util','RIEKF_util',  1,2,'-'; ...
 'EKF-util',  'EKF_util',    1,2,'--'; ...
 'RIEKF-glb', 'RIEKF_active',1,3,'-'; ...
 'EKF-glb',   'EKF_active',  1,3,'--'};
%% END CONFIGURATION
if nargin<1 || isempty(index_sigma), index_sigma=2; end
if nargin<2 || isempty(op), op=2; end
if nargin<3 || isempty(id_f), id_f=44; end
if nargin<4 || isempty(seriesStepGap), seriesStepGap=[]; end
if nargin<5 || isempty(saveCompareFigures), saveCompareFigures=true; end
if islogical(seriesStepGap), saveCompareFigures=seriesStepGap; seriesStepGap=[]; end
if nargin<6, options=struct(); end
assert(isstruct(options)&&isscalar(options),'options must be a scalar struct.');
for key=fieldnames(options)'
 assert(isfield(cfg,key{1}),'Unknown option: %s',key{1});
 cfg.(key{1})=options.(key{1});
end
if isempty(seriesStepGap), seriesStepGap=cfg.seriesStepGap; end
validateattributes(cfg.mcRuns,{'numeric'},{'vector','integer','positive','nonempty'});
assert(numel(unique(cfg.mcRuns))==numel(cfg.mcRuns),'Duplicate MC runs.');
assert(ismember(cfg.population,{'success','all'}),'Invalid population.');
validateattributes(seriesStepGap,{'numeric'},{'scalar','integer','positive'});
validateattributes(cfg.minContributors,{'numeric'},{'scalar','integer','positive'});
validateattributes(cfg.minContributorFraction,{'numeric'},{'scalar','real','finite','>=',0,'<=',1});
indices=100*index_sigma+cfg.mcRuns;
rootDir=fullfile(cfg.resultRoot,sprintf('%dresult%s',index_sigma,cfg.resultTag));
stats=struct([]);
for m=1:size(cfg.methods,1)
 pose={}; feature={}; included=[]; success=false(size(indices)); files=cell(size(indices));
 for k=1:numel(indices)
  files{k}=fullfile(rootDir,sprintf('%d%s%d%d%d.mat',indices(k),cfg.methods{m,2},op,cfg.methods{m,3},id_f));
  assert(isfile(files{k}),'Missing result: %s',files{k});
  a=load(files{k},'i','endReason','explCov','NEES_pose','NEES_f','ef2');
  assert(all(isfield(a,{'i','endReason','explCov','NEES_pose','NEES_f','ef2'})), ...
   'Missing required fields: %s',files{k});
  success(k)=strcmp(char(a.endReason),'noFrontier') && a.i<=cfg.maxSteps && a.explCov>=cfg.completionThreshold;
  if strcmp(cfg.population,'success') && ~success(k), continue; end
  p=a.NEES_pose(:); f=a.NEES_f(:); e=a.ef2(:);
  assert(numel(f)==numel(e),'Feature series length mismatch: %s',files{k});
  % Runners already normalize pose by 6 and feature marginals by 3.
  % A zero-feature time step saves zero NEES but NaN ef2: exclude it.
  f(~isfinite(e))=NaN; p(~isfinite(p))=NaN; f(~isfinite(f))=NaN;
  pose{end+1}=p; feature{end+1}=f; included(end+1)=k; %#ok<AGROW>
 end
 assert(~isempty(included),'No selected runs for %s.',cfg.methods{m,1});
 stats(m).label=cfg.methods{m,1}; stats(m).successMC=cfg.mcRuns(success);
 stats(m).includedMC=cfg.mcRuns(included); stats(m).sourceFiles=files(included);
 stats(m).poseRuns=pose; stats(m).featureRuns=feature;
 stats(m).minContributors=max(cfg.minContributors,ceil(cfg.minContributorFraction*numel(included)));
 [stats(m).poseMean,stats(m).poseN]=aggregate(pose,stats(m).minContributors);
 [stats(m).featureMean,stats(m).featureN]=aggregate(feature,stats(m).minContributors);
 fprintf('%-12s success=%3d/%d; plotted=%3d (%s)\n',stats(m).label,nnz(success),numel(indices),numel(included),cfg.population);
end
fig=figure('Color','w','WindowStyle','normal','Visible',cfg.visible,'Position',[100 100 1050 720]);
layout=tiledlayout(fig,2,1,'TileSpacing','compact','Padding','compact');
colors=[0 .447 .741; .850 .325 .098; .466 .674 .188];
for panel=1:2
 ax=nexttile(layout); hold(ax,'on'); h=gobjects(numel(stats),1);
 for m=1:numel(stats)
  if panel==1, y=stats(m).poseMean; else, y=stats(m).featureMean; end
  x=(1:seriesStepGap:numel(y))';
  h(m)=plot(ax,x,y(x),'Color',colors(cfg.methods{m,4},:),'LineStyle',cfg.methods{m,5},'LineWidth',1.5);
 end
 yline(ax,1,':k','HandleVisibility','off'); grid(ax,'on');
 set(ax,'FontSize',18,'Box','on'); xlabel(ax,'Step');
 if panel==1
  title(ax,'Robot pose'); lg=legend(ax,h,{stats.label},'Interpreter','none','NumColumns',3); lg.Layout.Tile='north';
 else
  title(ax,'Feature position');
 end
end
% No end-value padding. Denominators vary with termination time; inspect
% stats.poseN/featureN. The fraction uses each method's selected run count.
% Set minContributorFraction=0 and minContributors=1 for full curves.
% Feature NEES averages mapped-feature marginals, NOT joint-map NEES or the
% common-feature set used by the table's map error.
cfg.index_sigma=index_sigma; cfg.op=op; cfg.id_f=id_f; cfg.seriesStepGap=seriesStepGap;
if saveCompareFigures
 if ~isfolder(cfg.outputDir), mkdir(cfg.outputDir); end
 selection=sprintf('MC%d-%d_n%d',min(cfg.mcRuns),max(cfg.mcRuns),numel(cfg.mcRuns));
 base=fullfile(cfg.outputDir,sprintf('NEES_env%d_sigma%d_op%d_%s_%s',id_f,index_sigma,op,selection,cfg.population));
 exportgraphics(fig,[base '.png'],'Resolution',300); savefig(fig,[base '.fig']);
 save([base '_stats.mat'],'stats','cfg');
 fprintf('Saved: %s.png (plus .fig and _stats.mat)\n',base);
end
end

function [mu,n]=aggregate(series,minN)
len=max(cellfun(@numel,series)); matrix=nan(len,numel(series));
for k=1:numel(series), matrix(1:numel(series{k}),k)=series{k}; end
n=sum(isfinite(matrix),2); mu=mean(matrix,2,'omitnan'); mu(n<minN)=NaN;
end
