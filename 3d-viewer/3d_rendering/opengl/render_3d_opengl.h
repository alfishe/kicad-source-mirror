/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright (C) 2015-2016 Mario Luzeiro <mrluzeiro@ua.pt>
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef RENDER_3D_OPENGL_H
#define RENDER_3D_OPENGL_H

#include <kicad_gl/kiglad.h> // Must be included first

#include "../render_3d_base.h"
#include "layer_triangles.h"
#include "3d_spheres_gizmo.h"
#include "../lead_clip.h"

#include "../raytracing/shapes2D/polygon_2d.h"
#include "../raytracing/shapes2D/triangle_2d.h"
#include "../raytracing/shapes2D/4pt_polygon_2d.h"
#include "../raytracing/shapes2D/filled_circle_2d.h"
#include "../raytracing/shapes2D/ring_2d.h"
#include "../raytracing/shapes2D/round_segment_2d.h"

#include "3d_model.h"
#include "model_instancing.h"

#include "3d_cache/3d_info.h"

#include <geometry/eda_angle.h>
#include <pad.h> // For PAD_DRILL_POST_MACHINING_MODE

#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <stop_token>
#include <thread>

typedef std::map<PCB_LAYER_ID, std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED>> MAP_OGL_DISP_LISTS;

#define SIZE_OF_CIRCLE_TEXTURE 1024

/**
 * Object to render the board using openGL.
 */
class RENDER_3D_OPENGL : public RENDER_3D_BASE
{
public:
    explicit RENDER_3D_OPENGL( EDA_3D_CANVAS* aCanvas, BOARD_ADAPTER& aAdapter, CAMERA& aCamera );

    ~RENDER_3D_OPENGL();

    void SetCurWindowSize( const wxSize& aSize ) override;
    bool Redraw( bool aIsMoving ) override;

    int GetWaitForEditingTimeOut() override;

    void JoinBgWorker() override;
    bool IsSceneLoading() const override { return m_sceneLoading; }

    bool IsModelInstancing() const override { return m_modelsInstanced; }

    RENDER_3D_FRAME_STATS GetFrameStats() const override { return m_frameStats; }

    void SetFinishFrames( bool aFinish ) override { m_finishFrames = aFinish; }

    /// @brief Whether the last scene build saw this 3D layer visible (its geometry is complete, so
    /// showing it again needs no rebuild; hidden layers are skipped when drawing)
    bool LayerBuiltVisible( int aLayer3D ) const { return m_builtLayerFlags.test( aLayer3D ); }

    /// No scene load or hit-test rebuild running or requested
    bool IsHitTestReady() const { return !m_sceneLoading && !m_bgWorkerBusy && !m_hitTestDirty; }

    /// Once per completed scene: compiles the lists not drawn yet (layers built hidden), so no
    /// CPU triangles stay alive.
    void CompileBuiltLists() override;
    void StopBgWorker() override;

    void SetCurrentRollOverItem( BOARD_ITEM* aRollOverItem )
    {
        m_currentRollOverItem = aRollOverItem;
    }

    /**
     * Load footprint models if they are not already loaded, i.e. if m_3dModelMap is empty
     */
    void Load3dModelsIfNeeded();

    /**
     * Draw the loaded models with another material mode (realistic, diffuse, CAD), no reload.
     */
    void SetModelsMaterialMode( MATERIAL_MODE aMaterialMode );

    /**
     * Rebuild the raytracing hit-test scene in the background after a visibility change.
     */
    void RebuildHitTestAsync();

    void                                handleGizmoMouseInput( int mouseX, int mouseY );
    void                                updateGizmoSelection( glm::mat4 aCameraRotationMatrix );
    void                                setGizmoViewport( int x, int y, int width, int height );
    std::tuple<int, int, int, int>      getGizmoViewport() const;
    SPHERES_GIZMO::GizmoSphereSelection getSelectedGizmoSphere() const;
    void                                resetSelectedGizmoSphere();

private:
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> generateHoles( const LIST_OBJECT2D& aListHolesObject2d,
                                       const SHAPE_POLY_SET& aPoly, float aZtop, float aZbot,
                                       bool aInvertFaces,
                                       const BVH_CONTAINER_2D* aThroughHoles = nullptr );

    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> generateLayerList( const BVH_CONTAINER_2D* aContainer,
                                           const SHAPE_POLY_SET* aPolyList, PCB_LAYER_ID aLayer,
                                           const BVH_CONTAINER_2D* aThroughHoles = nullptr );

    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> generateEmptyLayerList( PCB_LAYER_ID aLayer );

    void addTopAndBottomTriangles( std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDst, const SFVEC2F& v0,
                                   const SFVEC2F& v1, const SFVEC2F& v2, float top, float bot );

    void addObjectTriangles( const RING_2D* aRing, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                             float aZtop, float aZbot );

    void addObjectTriangles( const POLYGON_4PT_2D* aPoly, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                             float aZtop, float aZbot );

    void addObjectTriangles( const FILLED_CIRCLE_2D* aCircle, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                             float aZtop, float aZbot );

    void addObjectTriangles( const TRIANGLE_2D* aTri, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                             float aZtop, float aZbot );

    void addObjectTriangles( const ROUND_SEGMENT_2D* aSeg, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                             float aZtop, float aZbot );

    void renderSolderMaskLayer( PCB_LAYER_ID aLayerID, float aZPos, bool aShowThickness,
                                bool aSkipRenderHoles );

    void renderBoardBody( bool aSkipRenderHoles );

    void getLayerZPos( PCB_LAYER_ID aLayerID, float& aOutZtop, float& aOutZbot ) const;

    void generateRing( const SFVEC2F& aCenter, float aInnerRadius, float aOuterRadius,
                       unsigned int aNr_sides_per_circle,
                       std::vector< SFVEC2F >& aInnerContourResult,
                       std::vector< SFVEC2F >& aOuterContourResult, bool aInvertOrder );

    void generateCylinder( const SFVEC2F& aCenter, float aInnerRadius, float aOuterRadius, float aZtop, float aZbot,
                           unsigned int aNr_sides_per_circle, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer );

    void generateInvCone( const SFVEC2F& aCenter, float aInnerRadius, float aOuterRadius, float aZtop, float aZbot,
                          unsigned int aNr_sides_per_circle, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                          EDA_ANGLE aAngle, bool aIsFront );

    void generateDisk( const SFVEC2F& aCenter, float aRadius, float aZ,
                       unsigned int aNr_sides_per_circle, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                       bool aTop );

    void generateDimple( const SFVEC2F& aCenter, float aRadius, float aZ, float aDepth,
                         unsigned int aNr_sides_per_circle, std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                         bool aTop );

    void generateViasAndPads();

    bool appendPostMachiningGeometry( std::shared_ptr<TRIANGLE_DISPLAY_LIST> aDstLayer,
                                      const SFVEC2F& aHoleCenter,
                                      PAD_DRILL_POST_MACHINING_MODE aMode,
                                      int aSizeIU,
                                      int aDepthIU,
                                      const EDA_ANGLE& aAngle,
                                      float aHoleInnerRadius,
                                      float aZSurface,
                                      bool aIsFront,
                                      float aPlatingThickness3d,
                                      float aUnitScale,
                                      float* aZEnd );

    void generateComplexHoles( float aPlatingThickness3d, float aUnitScale );

    void generateSimplePlatedHoleShells( int aPlatingThickness, float aUnitScale );

    void generateViaCovers( float aPlatingThickness3d, float aUnitScale );

    /**
     * Load footprint models from the cache and load it to deferred openGL lists
     * (#MODEL_3D_DEFERRED) objects.
     *
     * This map of models will work as a local cache for this render. (cache based on
     * MODEL_3D_DEFERRED with openGL lists in GPU memory on request)
     * @param aStop the stop token to allow cancellation of the loading process.
     */
    void load3dModels( std::stop_token aStop = std::stop_token() );

    /// Bounds of the board and every footprint model in 3D units (render thread, after a reload).
    void updateSceneBounds();

    /// The camera's projection with near / far planes fitted to the scene (perspective).
    glm::mat4 projectionMatrix();

    /// Lead clip of a footprint's model (cached until the next reload).
    std::optional<LEAD_CLIP> leadClip( const FOOTPRINT* aFootprint, const wxString& aModelFile,
                                       const glm::mat4& aModelWorld );

    void createPlaceholderModel();
    struct MODELTORENDER
    {
        glm::mat4 m_modelWorldMat;
        std::shared_ptr<MODEL_3D> m_model;
        float m_opacity;
        bool m_isTransparent;
        bool m_isSelected;
        std::optional<LEAD_CLIP> m_leadClip;

        MODELTORENDER( glm::mat4 aModelWorldMat,
                       std::shared_ptr<MODEL_3D> aModel,
                       float aOpacity,
                       bool aIsTransparent,
                       bool aIsSelected,
                       std::optional<LEAD_CLIP> aLeadClip = std::nullopt ) :
                       m_modelWorldMat( std::move( aModelWorldMat ) ),
                       m_model( std::move( aModel ) ),
                       m_opacity( aOpacity ),
                       m_isTransparent( aIsTransparent ),
                       m_isSelected( aIsSelected ),
                       m_leadClip( aLeadClip )
        {
        }
    };

    /// A model (or placeholder) of a shown footprint in the frame being drawn
    struct FRAME_MODEL
    {
        glm::mat4 m_modelWorldMat;
        std::shared_ptr<MODEL_3D> m_model;
        std::optional<LEAD_CLIP> m_leadClip;
        float m_opacity;             ///< opacity in the transparent pass
        bool m_opaquePass;
        bool m_transparentPass;
        bool m_highlight;
        bool m_isSelected;
        bool m_flipped;
    };

    void renderPlaceholderForFootprint( const glm::mat4& aFpMatrix, const FOOTPRINT* aFootprint, bool aHighlight,
                                        float aOpacity );

    void renderExtrudedBodies();

    void renderOpaqueModels( const glm::mat4 &aCameraViewMatrix );

    void renderExtrudedBodies( bool aTransparentPass, bool aSelectedOnly = false );


    /// @brief The selected / hovered parts drawn again with a depth bias towards the camera:
    /// coincident faces of other parts cannot show through or flicker
    void renderSelectionOnTop( const glm::mat4& aCameraViewMatrix );

    void renderTransparentModels( const glm::mat4 &aCameraViewMatrix );

    void renderModel( const glm::mat4 &aCameraViewMatrix, const MODELTORENDER &aModelToRender,
                      const SFVEC3F &aSelColor, const SFVEC3F *aCameraWorldPos );

    /// The opaque pass with one draw per model and material for all its copies
    void renderModelsInstanced( const glm::mat4& aCameraViewMatrix, const std::list<MODELTORENDER>& aRenderList,
                                const SFVEC3F& aSelColor );


    void get3dModelsSelected( std::list<MODELTORENDER> &aDstRenderList, bool aGetTop, bool aGetBot,
                              bool aRenderTransparentOnly, bool aRenderSelectedOnly );

    /// Gather the models of every shown footprint once per frame, for all model passes
    void collectFrameModels();

    void get3dModelsFromFootprint( const FOOTPRINT* aFootprint, bool aHighlight );

    void setLightFront( bool enabled );
    void setLightTop( bool enabled );
    void setLightBottom( bool enabled );

    /**
     * Create a 3D grid to an OpenGL display list.
     *
     * A horizontal grid (XY plane and Z = 0, and a vertical grid (XZ plane and Y = 0).
     */
    void generate3dGrid( GRID3D_TYPE aGridType );

    // Materials
    void setupMaterials();

    void setCopperMaterial();
    void setPlatedCopperAndDepthOffset( PCB_LAYER_ID aLayer_id );
    void unsetDepthOffset();

    void setLayerMaterial( PCB_LAYER_ID aLayerID );

    bool initializeOpenGL();

    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> createBoard( const SHAPE_POLY_SET&   aBoardPoly,
                                                              const BVH_CONTAINER_2D* aThroughHoles = nullptr,
                                                              bool                    aTransparent = false );

    /**
     * Create ring-shaped plugs for holes that have backdrill or post-machining.
     * These plugs represent the board material that remains in the hole where
     * the backdrill or post-machining didn't reach.
     */
    void backfillPostMachine();

    void reload();

    void setArrowMaterial();

    void freeAllLists();

    void releaseRetiredRenderPtrs();

    void startBgWorker();
    void bgWorker( std::stop_token aStop );
    void runHitTestRebuild( std::stop_token aStop );
    void sendRefreshView();

    struct
    {
        SMATERIAL m_Paste;
        SMATERIAL m_Adhesive;
        SMATERIAL m_SilkSBot;
        SMATERIAL m_SilkSTop;
        SMATERIAL m_SolderMask;
        SMATERIAL m_EpoxyBoard;
        SMATERIAL m_NonPlatedCopper; // raw copper
        SMATERIAL m_Copper;
        SMATERIAL m_Plastic;
        SMATERIAL m_GrayMaterial;
    } m_materials;

    EDA_3D_CANVAS*       m_canvas;
    std::jthread         m_bgWorkerThread;
    std::atomic<bool>    m_bgWorkerBusy{ false };
    std::atomic<bool>    m_sceneLoading{ false };   ///< reload started, scene not complete yet
    std::atomic<bool>    m_hitTestDirty{ false };
    std::atomic<bool>    m_compileBuiltPending{ false };
    std::recursive_mutex m_renderMutex;

private:
    // Helper functions for safe access
    template <typename T>
    void assignRenderPtr( std::shared_ptr<T>& aDst, std::shared_ptr<T> aVal )
    {
        std::lock_guard lock( m_renderMutex );
        retireRenderPtr( aDst );
        aDst = std::move( aVal );
    }

    template <typename TMap>
    void assignRenderMap( TMap& aMap, const typename TMap::key_type& aKey, typename TMap::mapped_type aVal )
    {
        std::lock_guard lock( m_renderMutex );
        typename TMap::mapped_type& slot = aMap[aKey];
        retireRenderPtr( slot );
        slot = std::move( aVal );
    }

    template <typename T>
    void retireRenderPtr( std::shared_ptr<T>& aPtr )
    {
        if( aPtr )
            m_retiredRenderPtrs.push_back( std::move( aPtr ) );
    }

private:
    // Access to the following members must be protected by m_renderMutex:
    MAP_OGL_DISP_LISTS  m_layers;
    MAP_OGL_DISP_LISTS  m_fpTextLayers[BOARD_ADAPTER::FP_TEXT_KIND_COUNT]; ///< drawn by visibility
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_platedPadsFront;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_platedPadsBack;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_offboardPadsFront;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_offboardPadsBack;
    MAP_OGL_DISP_LISTS  m_outerLayerHoles;
    MAP_OGL_DISP_LISTS  m_innerLayerHoles;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_board;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_boardWithHoles;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_postMachinePlugs;     ///< Board material plugs for backdrill/counterbore/countersink
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_antiBoard;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_frontOuterThroughHoles;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_backOuterThroughHoles;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_outerThroughHoleRings;
    std::vector<std::shared_ptr<void>>           m_retiredRenderPtrs;

    GLuint              m_circleTexture;

    GLuint              m_grid;             ///< oGL list that stores current grid
    GRID3D_TYPE         m_lastGridType;     ///< Stores the last grid type.

    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_complexPlatedHoles;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_padHoles;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_viaFrontCover;
    std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED> m_viaBackCover;

    // Caches
    std::map<wxString, std::shared_ptr<MODEL_3D_DEFERRED>> m_3dModelMap;

    /// The models do not depend on board layers: a reload with the same material mode and model
    /// cache keeps them (a layer toggle would otherwise rebuild and upload every model again)
    bool                 m_keepModelsOnReload = false;
    BBOX_3D              m_sceneBounds;

    /// Per model file: sample points and mount metadata, for the lead clip
    std::map<wxString, std::pair<std::vector<SFVEC3F>, MODEL_MOUNT_META>> m_modelMount;

    /// Per kept model file: the resolved path and its KIPLATFORM::IO::TimestampFile when it was
    /// read; a reload drops a kept model whose file changed on disk
    std::map<wxString, std::pair<wxString, long long>> m_modelFiles;

    /// Lead clip per footprint model, computed on first draw after a reload
    std::map<const FOOTPRINT*, std::map<wxString, std::optional<LEAD_CLIP>>> m_leadClips;
    std::atomic<bool>    m_sceneBoundsValid{ false };
    std::bitset<LAYER_3D_END> m_builtLayerFlags;   ///< see LayerBuiltVisible()
    MATERIAL_MODE        m_modelsMaterialMode = MATERIAL_MODE::NORMAL;
    const S3D_CACHE*     m_modelsCache = nullptr;
    std::map<std::array<float, 9>, glm::mat4>              m_3dModelMatrixMap;
    std::vector<FRAME_MODEL> m_frameModels;   ///< see collectFrameModels(), empty between frames
    MODEL_INSTANCING m_modelInstancing;
    bool             m_modelsInstanced = false;

    RENDER_3D_FRAME_STATS m_frameStats;
    bool                  m_finishFrames = false;
    std::vector<MODEL_INSTANCING::INSTANCE> m_modelInstances;   ///< reused by renderModelsInstanced()

    BOARD_ITEM*         m_currentRollOverItem;

    SHAPE_POLY_SET m_antiBoardPolys; ///< The negative polygon representation of the board
                                     ///< outline.
    SPHERES_GIZMO* m_spheres_gizmo;
    std::shared_ptr<MODEL_3D>      m_placeholderModel = nullptr;

    std::map<const FOOTPRINT*, std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED>> m_extrudedBodyLists;
    std::map<const FOOTPRINT*, std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED>> m_extrudedPadLists;
    std::map<const FOOTPRINT*, std::shared_ptr<OPENGL_RENDER_LIST_DEFERRED>> m_extrudedPegLists;
};

#endif // RENDER_3D_OPENGL_H
