#include <assimp/Importer.hpp>
#include <assimp/Exporter.hpp>
#include <assimp/postprocess.h>
#include <iostream>
#include <assimp/config.h>
int main(int argc,char**argv){
 if(argc!=3)return 2;
 Assimp::Importer importer;
 importer.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION,true);
 auto scene=importer.ReadFile(argv[1],aiProcess_Triangulate|aiProcess_PreTransformVertices);
 if(!scene){std::cerr<<importer.GetErrorString();return 1;}
 Assimp::Exporter exporter;
 if(exporter.Export(scene,"obj",argv[2])!=AI_SUCCESS){std::cerr<<exporter.GetErrorString();return 1;}
}
