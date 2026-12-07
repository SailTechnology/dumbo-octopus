// Read the already-open V1 document without rebuilding, saving, switching
// configuration, closing documents, or terminating the SolidWorks process.
using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Web.Script.Serialization;
using SolidWorks.Interop.sldworks;
class ExportCurrentModel {
 static object[] A(object value){return value as object[]??new object[0];}
 static double[] D(object value){return ((Array)value).Cast<object>().Select(Convert.ToDouble).ToArray();}
 static string Hash(string path){using(var f=new FileStream(path,FileMode.Open,FileAccess.Read,FileShare.ReadWrite))using(var h=SHA256.Create())return BitConverter.ToString(h.ComputeHash(f)).Replace("-","").ToLowerInvariant();}
 static void Json(string path,object value){File.WriteAllText(path,new JavaScriptSerializer{MaxJsonLength=int.MaxValue}.Serialize(value),new System.Text.UTF8Encoding(false));}
 [STAThread] static int Main(string[] args){try{
  int expected=int.Parse(args[0]);string input=Path.GetFullPath(args[1]),output=Path.GetFullPath(args[2]);
  Directory.CreateDirectory(output);
  var sw=(ISldWorks)Activator.CreateInstance(Type.GetTypeFromProgID("SldWorks.Application"));
  if(sw.GetProcessID()!=expected)throw new Exception("Unexpected SolidWorks process; no document accessed");
  var docs=A(sw.GetDocuments()).Cast<IModelDoc2>().ToArray();
  var doc=docs.FirstOrDefault(d=>string.Equals(d.GetPathName(),input,StringComparison.OrdinalIgnoreCase));
  if(doc==null)throw new Exception("V1 assembly is not already open");
  // Restore the visible/user-controlled state changed by the legacy exporter.
  sw.Visible=true;sw.UserControl=true;
  bool dirtyBefore=doc.GetSaveFlag();string config=doc.ConfigurationManager.ActiveConfiguration.Name;
  var sources=new Dictionary<string,string>();sources[input]=Hash(input);
  var parts=new List<object>();var components=new List<object>();var keys=new Dictionary<string,int>();
  foreach(IComponent2 c in A(((IAssemblyDoc)doc).GetComponents(false))){
   if(c.IsSuppressed())continue;
   var p=c.GetModelDoc2() as IModelDoc2;if(p==null||p.GetType()!=1)continue;
   string path=p.GetPathName(),key=path+"|"+c.ReferencedConfiguration;
   if(!keys.ContainsKey(key)){
    if(p.ConfigurationManager.ActiveConfiguration.Name!=c.ReferencedConfiguration)throw new Exception("Part configuration differs: "+path);
    int index=parts.Count;string mesh="part_"+index.ToString("D3")+".f32";
    float[] triangles=((IPartDoc)p).GetTessTriangles(true) as float[];
    if(triangles==null||triangles.Length==0||triangles.Length%9!=0)throw new Exception("Missing tessellation: "+path);
    float[] normals=((IPartDoc)p).GetTessNorms() as float[];
    using(var writer=new BinaryWriter(File.Create(Path.Combine(output,mesh))))foreach(float value in triangles)writer.Write(value);
    string normalFile=null;if(normals!=null&&normals.Length==triangles.Length){normalFile="part_"+index.ToString("D3")+"_normals.f32";using(var writer=new BinaryWriter(File.Create(Path.Combine(output,normalFile))))foreach(float value in normals)writer.Write(value);}
    sources[path]=Hash(path);keys[key]=index;
    parts.Add(new{index=index,path=path,configuration=c.ReferencedConfiguration,mesh=mesh,normals=normalFile,triangles=triangles.Length/9});
    Console.WriteLine("MESH "+index+" "+p.GetTitle()+" triangles="+triangles.Length/9);
   }
   components.Add(new{name=c.Name2,part=keys[key],visible=c.Visible,transform=D(c.GetTotalTransform(false).ArrayData)});
  }
  var checks=sources.Select(k=>new{path=k.Key,before=k.Value,after=Hash(k.Key)}).ToArray();
  if(checks.Any(c=>c.before!=c.after))throw new Exception("Source changed during extraction; output is not accepted");
  Json(Path.Combine(output,"model_source.json"),new{source=input,configuration=config,units="meters; SolidWorks XYZ, Y up",pid=expected,noSave=true,noRebuild=true,dirtyBefore=dirtyBefore,dirtyAfter=doc.GetSaveFlag(),parts=parts,components=components,sources=checks});
  Console.WriteLine("DONE parts="+parts.Count+" components="+components.Count);return 0;
 }catch(Exception error){Console.Error.WriteLine(error);return 1;}}
}
