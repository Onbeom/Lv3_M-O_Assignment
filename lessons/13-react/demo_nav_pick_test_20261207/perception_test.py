"""Test-only image box + aligned depth -> map-frame grasp/position candidates.

No ROS, robot publishing, certified grasp or calibrated semantic confidence. Existing pure geometry is
read/imported unchanged. Unknown posture, invalid depth, stale samples and unverified calibration stop here.
"""
import json
import base64
import io
import math
from pathlib import Path
import sys
from urllib.request import Request, urlopen

import numpy as np

LESSON = Path(__file__).resolve().parent.parent
if str(LESSON) not in sys.path: sys.path.insert(0, str(LESSON))
from recycle_grasp_candidate import grasp_candidates,bbox_iou
from recycle_geometry import candidates
from semantic_observation import StillWindow,IDENTITY,valid_observation,observation_binding


def bbox_from_response(response, width, height, label):
    if not isinstance(response, dict) or set(response) != {'found','label','bbox'}:
        raise ValueError('invalid visual response schema')
    if response['found'] is False: return None
    if response['found'] is not True or response['label'] != label:
        raise ValueError('visual target mismatch')
    b = response['bbox']
    if not isinstance(b, list) or len(b) != 4 or any(type(x) is not int for x in b):
        raise ValueError('pixel box must have four integers')
    if not 0 <= b[0] < b[2] <= width or not 0 <= b[1] < b[3] <= height:
        raise ValueError('visual box outside image')
    return b


def visual_box(jpeg_b64, width, height, label):
    """DIAGNOSTIC ONLY: observed to point at the gripper in llm_visual_result.json. Not a motion input."""
    if label not in ('can','pet','pack'): raise ValueError('unknown target class')
    schema = {'type':'object','additionalProperties':False,'properties':{
        'found':{'type':'boolean'},'label':{'type':'string','enum':[label]},
        'bbox':{'type':'array','items':{'type':'integer'},'minItems':4,'maxItems':4}},
        'required':['found','label','bbox']}
    prompt = (f'Locate ONE {label} product in this {width}x{height} image. '
              'can=코카콜라250ml, pet=몬스터볼소다220ml bottle without decorative ball, '
              'pack=초코에몽190ml rectangular drink carton. '
              'bbox is exact pixel [left,top,right,bottom], not normalized 0..1000. '
              'It must enclose the entire target. If missing/ambiguous use found=false and bbox=[0,0,0,0]. '
              'Do not include the robot gripper or background. Do not claim a grasp success.')
    body = dict(model='gemma4:e4b',stream=False,think=False,format=schema,
                options={'num_ctx':4096,'num_predict':160,'temperature':0.},
                messages=[{'role':'user','content':prompt,'images':[jpeg_b64]}])
    request = Request('http://127.0.0.1:11434/api/chat',data=json.dumps(body).encode(),
                      headers={'Content-Type':'application/json'})
    with urlopen(request,timeout=60) as response: raw=json.load(response)
    parsed=json.loads(raw['message']['content'])
    return bbox_from_response(parsed,width,height,label),dict(source='ollama_visual_box',raw=parsed,
        semantic_accuracy_validated=False,confidence_calibrated=False)


def classify_region_crops(crops,source_binding=None):
    """Classify depth-provided image crops; the LLM never invents a box or metric coordinate.

    crops: [(candidate_id, jpeg_b64), ...], IDs supplied by measured-depth components.
    Captured geometry becomes stale during inference; reacquisition/association is mandatory afterward.
    """
    if not 1<=len(crops)<=8 or len({i for i,_ in crops})!=len(crops):
        raise ValueError('one to eight distinct measured candidate IDs required')
    ids=[i for i,_ in crops]
    if any(type(i) is not int for i in ids):raise ValueError('integer candidate IDs required')
    schema={'type':'object','additionalProperties':False,'properties':{'objects':{'type':'array',
        'minItems':len(crops),'maxItems':len(crops),'items':{'type':'object','additionalProperties':False,
        'properties':{'id':{'type':'integer','enum':ids},'label':{'type':'string',
        'enum':['can','pet','pack','other','unknown']}},'required':['id','label']}}},'required':['objects']}
    prompt=(f'Classify the cropped images in the EXACT given order, with candidate IDs {ids}. '
            'can = a metal beverage can; pet = a plastic beverage bottle; '
            'pack = a rectangular coated-paper drink carton, including 초코에몽. '
            'Robot gripper, brackets, floor, wall, carton shipping boxes = other. '
            'If not recognizable use unknown. Return exactly one id/label per image. '
            'Do not output coordinates, motion, certainty percentages, or grasp claims.')
    body=dict(model='gemma4:e4b',stream=False,think=False,format=schema,
              options={'num_ctx':4096,'num_predict':200,'temperature':0.},
              messages=[{'role':'user','content':prompt,'images':[data for _,data in crops]}])
    req=Request('http://127.0.0.1:11434/api/chat',data=json.dumps(body).encode(),
                headers={'Content-Type':'application/json'})
    with urlopen(req,timeout=60) as response:raw=json.load(response)
    result=json.loads(raw['message']['content'])
    objects=result.get('objects') if isinstance(result,dict) else None
    if (not isinstance(objects,list) or len(objects)!=len(ids)
            or any(not isinstance(d,dict) or set(d)!={'id','label'} or type(d['id']) is not int
                   or d['label'] not in ('can','pet','pack','other','unknown') for d in objects)
            or sorted(d['id'] for d in objects)!=sorted(ids)):
        raise ValueError('classifier returned unknown/duplicate IDs or invalid labels')
    return dict(objects=objects,source='ollama_crop_classification',
                semantic_accuracy_validated=False,confidence_calibrated=False,
                geometry_reobservation_required=True,actual_arm_command_allowed=False,
                observation_binding=source_binding)


def select_unique_target(classification,label,regions=None,inference=None):
    ids=[d['id'] for d in classification['objects'] if d['label']==label]
    if len(ids)!=1:return dict(decision='reobserve',reason='missing_or_ambiguous_semantic_match')
    result=dict(decision='diagnostic_candidate_id_only',id=ids[0],geometry_reobservation_required=True,
                actual_arm_command_allowed=False)
    if regions is None:return result
    if (not regions.get('valid') or classification.get('observation_binding')!=regions.get('binding')
            or regions.get('binding')!=observation_binding(regions)):
        return dict(decision='reobserve',reason='semantic_source_binding_mismatch',actual_arm_command_allowed=False)
    obs=regions['observation']
    if (not isinstance(inference,dict) or inference.get('clock_id')!=obs['clock_id']
            or inference.get('request_id')!=obs['request_id']
            or not isinstance(inference.get('ended_t'),(float,int)) or not math.isfinite(inference['ended_t'])
            or inference['ended_t']<obs['generated_t']):
        return dict(decision='reobserve',reason='inference_time_or_identity_mismatch',actual_arm_command_allowed=False)
    result.update(decision='candidate_id_only',observation_binding=regions['binding'],inference=inference.copy())
    return result


def measured_regions(depth,unit,k,t_map_camera,plane_map,usable_mask,stamps,now,calibration_verified=False,observation=None):
    if not valid_observation(observation,stamps.get('depth',float('nan'))):
        return dict(valid=False,reason='missing_or_invalid_observation_identity',objects=[])
    result=candidates(depth,unit,k,t_map_camera,plane_map,usable_mask,stamps,now,calibration_verified)
    if not result['valid']:return dict(valid=False,reason=result['reason'],objects=[])
    regions=dict(valid=True,stamp=stamps['depth'],objects=[dict(id=i,**d) for i,d in enumerate(result['objects'])],
                 actual_arm_command_allowed=False,source='measured_depth_components',observation=observation.copy())
    regions['binding']=observation_binding(regions)
    return regions


def encode_measured_crops(rgb,regions):
    from PIL import Image
    im=Image.fromarray(np.asarray(rgb,dtype=np.uint8))
    if not regions.get('valid'):raise ValueError('no validated depth regions')
    crops=[]
    for d in regions['objects']:
        if d['touches_frame_edge']:continue
        box=d['bbox_xyxy'];buf=io.BytesIO()
        im.crop(box).save(buf,format='JPEG',quality=90)
        crops.append((d['id'],base64.b64encode(buf.getvalue()).decode()))
    if not crops:raise ValueError('no interior depth components')
    if len(crops)>8:raise ValueError('too_many_components_reobserve_not_silent_truncation')
    return crops


def reobserve_selection(selection,old,fresh,now,stationarity):
    """Old semantics is identity history only; commands would need the NEW depth observation.

    During classification the robot/camera must remain still. Across a Nav2 trip, classify again.
    An old image is never made fresh by changing its timestamp to the current processing time.
    """
    def fail(reason):return dict(decision='reobserve',reason=reason,actual_arm_command_allowed=False)
    if selection.get('decision')!='candidate_id_only':return fail('no_unique_selection')
    if not old.get('valid') or not fresh.get('valid'):return fail('missing_depth_regions')
    if not math.isfinite(now) or not 0<=now-fresh['stamp']<=.5:return fail('fresh_depth_stale')
    if (old.get('binding')!=observation_binding(old) or fresh.get('binding')!=observation_binding(fresh)
            or selection.get('observation_binding')!=old['binding']):return fail('semantic_or_depth_binding_mismatch')
    a,b=old['observation'],fresh['observation'];inf=selection.get('inference',{})
    if any(a[k]!=b[k] for k in IDENTITY):return fail('observation_identity_changed')
    if (inf.get('request_id')!=a['request_id'] or inf.get('clock_id')!=a['clock_id']
            or not isinstance(inf.get('ended_t'),(float,int)) or not math.isfinite(inf['ended_t'])):
        return fail('inference_identity_missing')
    if b['sequence']<=a['sequence'] or b['generated_t']<=max(a['generated_t'],inf['ended_t']):
        return fail('not_a_new_frame_after_inference')
    if not isinstance(stationarity,StillWindow) or not stationarity.covers(
            a['generated_t'],b['generated_t'],a['owner_id'],a['motion_generation'],a['clock_id']):
        return fail('continuous_stationarity_not_proven')
    selected=[o for o in old['objects'] if o['id']==selection['id']]
    if len(selected)!=1:return fail('unknown_old_component_id')
    old_target=selected[0];matches=[]
    for d in fresh['objects']:
        if d['touches_frame_edge']:continue
        if (math.dist(d['visible_surface_median_world'],old_target['visible_surface_median_world'])<=.03
                and bbox_iou(d['bbox_xyxy'],old_target['bbox_xyxy'])>=.4):matches.append(d)
    if len(matches)!=1:return fail('missing_or_ambiguous_fresh_association')
    d=matches[0]
    return dict(decision='fresh_component',id=d['id'],bbox=d['bbox_xyxy'],stamp=fresh['stamp'],
                source='new_measured_depth_not_old_semantic_stamp',actual_arm_command_allowed=False)


def locate_from_depth(box, label, depth, unit, k, t_map_camera, plane_map, usable_mask,
                      stamps, now, calibration_verified=False):
    """Explicit sensor stamps/usable robot mask/calibration; never fill missing evidence with success."""
    depth=np.asarray(depth)
    if depth.ndim != 2: raise ValueError('aligned depth must be a 2D image')
    bbox_from_response(dict(found=True,label=label,bbox=box),depth.shape[1],depth.shape[0],label)
    if label not in ('can','pet','pack'): raise ValueError('unsupported target')
    result=grasp_candidates([box],depth,unit,k,t_map_camera,plane_map,usable_mask,stamps,now,
                            calibration_verified=calibration_verified,label_hints=[label])[0]
    if result['decision'] != 'candidate':
        return dict(decision=result['decision'],reason=result['reason'],geometry=result,
                    actual_arm_command_allowed=False)
    return dict(decision='candidate',label=label,point=result['grasp_point_world'],frame='map',
                stamp=min(stamps.values()),depth_valid=True,ambiguous=False,source='visual_box_plus_measured_depth',
                grasp_pose_certified=False,actual_arm_command_allowed=False,geometry=result,
                note='Visible geometry candidate; live semantic, TF and collision checks still required.')
